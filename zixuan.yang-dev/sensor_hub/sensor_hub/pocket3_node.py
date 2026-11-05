"""Pocket 3 UVC image acquisition, raw state feedback and USB control.

Capture continuously drains the camera into a one-frame handoff. ROS image
publication and control polling have independent rates. All image/state stamps
are host receive times, not camera exposure or calibrated pose timestamps.
"""
from __future__ import annotations

import argparse
from array import array
from collections import deque
import fcntl
import hashlib
import math
import os
import threading
import time
from typing import Optional

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from sensor_hub_msgs.msg import Pocket3State
from sensor_hub_msgs.srv import SetPocket3Control

from .config import active_streams, get_section
from .node_utils import StatusPublisher, declare_config, qos_profile, status_values
from .pocket3_device import Pocket3Device
from .pocket3_roll import Pocket3RollReader


RAW_TO_RAD = math.pi / (180.0 * 3600.0)
CONTROL_NAMES = {"pan": "pan_absolute", "tilt": "tilt_absolute", "zoom_raw": "zoom_absolute"}
DEFAULT_DEVICE = "/dev/v4l/by-id/usb-DJI_DJIPocket3_123456789ABCDEF-video-index0"


def _stamp(message, receive_ns):
    message.header.stamp.sec = int(receive_ns // 1000000000)
    message.header.stamp.nanosec = int(receive_ns % 1000000000)


def _rate(times):
    return (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else 0.0


def _writable(descriptor, valid):
    return bool(valid and descriptor and descriptor.get("type") == 1
                and descriptor.get("step", 0) > 0
                and descriptor.get("minimum", 0) <= descriptor.get("maximum", -1)
                and not descriptor.get("flags", 0) & (1 | 2 | 4 | 16))


class Pocket3Node(Node):
    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("pocket3_node")
        self._stop = threading.Event()
        self._reconnect = threading.Event()
        self._state_lock = threading.Lock()
        self._device_lock = threading.Lock()
        self._device = None
        self._capture_thread = None
        self._poll_thread = None
        self._roll_thread = None
        self._destroyed = False
        try:
            config = declare_config(self, config_path)
            settings = get_section(config, "pocket3")
            self.device_path = os.path.expanduser(str(settings.get("device", DEFAULT_DEVICE)))
            self.capture_width = int(settings.get("capture_width", 1280))
            self.capture_height = int(settings.get("capture_height", 720))
            self.capture_fps = float(settings.get("capture_fps", 30.0))
            self.width = int(settings.get("width", 1280))
            self.height = int(settings.get("height", 720))
            self.publish_fps = float(settings.get("publish_fps", 30.0))
            self.hd_width = int(settings.get("hd_width", 1280))
            self.hd_height = int(settings.get("hd_height", 720))
            self.hd_publish_fps = float(settings.get("hd_publish_fps", 1.0))
            self.low_width = int(settings.get("low_width", 640))
            self.low_height = int(settings.get("low_height", 360))
            self.low_publish_fps = float(settings.get("low_publish_fps", 1.0))
            self.status_poll_hz = float(settings.get("status_poll_hz", 10.0))
            self.frame_id = str(settings.get("frame_id", "pocket3_camera_optical_frame"))
            self.state_frame_id = str(settings.get("state_frame_id", "pocket3_device_frame"))
            self.reconnect_seconds = float(settings.get("reconnect_seconds", 2.0))
            self.startup_timeout = float(settings.get("startup_timeout_sec", 10.0))
            self.frame_timeout = float(settings.get("frame_timeout_sec", 2.0))
            self.state_timeout = float(settings.get("state_timeout_sec", 2.0))
            self.roll_helper_path = os.path.expanduser(str(settings.get("roll_helper_path", "/dev/pocket3_roll")))
            self._roll_reader = Pocket3RollReader(self.device_path, self.roll_helper_path,
                                                  max_age_seconds=self.state_timeout)
            enabled_streams = active_streams(config)
            self.raw_enabled = "streams" not in config or "pocket3_image" in enabled_streams
            self.hd_enabled = "pocket3_image_hd" in enabled_streams
            self.low_enabled = "pocket3_image_low" in enabled_streams
            self.image_enabled = self.raw_enabled or self.hd_enabled or self.low_enabled
            for name in ("capture_fps", "publish_fps", "hd_publish_fps", "low_publish_fps", "status_poll_hz", "reconnect_seconds",
                         "startup_timeout", "frame_timeout", "state_timeout"):
                if not math.isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                    raise ValueError("pocket3.%s must be finite and positive" % name)
            if min(self.capture_width, self.capture_height, self.width, self.height,
                   self.hd_width, self.hd_height, self.low_width, self.low_height) <= 0:
                raise ValueError("Pocket 3 image dimensions must be positive")
            for width, height in ((self.width, self.height), (self.hd_width, self.hd_height),
                                  (self.low_width, self.low_height)):
                if width > self.capture_width or height > self.capture_height:
                    raise ValueError("Pocket 3 output cannot exceed capture dimensions")
            if max(self.publish_fps, self.hd_publish_fps, self.low_publish_fps) > self.capture_fps:
                raise ValueError("Pocket 3 output FPS cannot exceed capture_fps")
            if not self.frame_id or not self.state_frame_id or not self.device_path:
                raise ValueError("Pocket 3 device and frame IDs must be nonempty")

            self._latest_frame = None
            self._frame_sequence = 0
            self._published_sequence = 0
            self._captured_count = 0
            self._published_count = 0
            self._state_read_count = 0
            self._control_command_count = 0
            self._last_publish = None
            self._last_publish_timestamp_ns = None
            for prefix in ("hd", "low"):
                setattr(self, "_" + prefix + "_published_sequence", 0)
                setattr(self, "_" + prefix + "_published_count", 0)
                setattr(self, "_" + prefix + "_last_publish", None)
                setattr(self, "_" + prefix + "_last_publish_timestamp_ns", None)
                setattr(self, "_" + prefix + "_next_publish", None)
                setattr(self, "_" + prefix + "_image_error", "")
            self._last_state_read = None
            self._last_state_read_ns = 0
            self._state_values = {}
            self._roll_packet = {}
            self._last_roll_read = None
            self._roll_error = "waiting for roll helper readback"
            self._roll_generation = 0
            self._controls = {}
            self._connected = False
            self._phase = "starting"
            self._image_error = ""
            self._state_error = "waiting for first device readback"
            self._capture_started = time.monotonic()
            self._capture_times = deque(maxlen=90)
            self._publish_times = deque(maxlen=90)
            self._negotiated_capture = {}
            self._last_command = ""
            self._groups = [MutuallyExclusiveCallbackGroup() for _ in range(5)]
            streams = get_section(config, "streams")
            qoses = get_section(config, "qos")
            image_qos = get_section(get_section(streams, "pocket3_image"), "qos") or qoses.get("image", {"depth": 2})
            hd_qos = get_section(get_section(streams, "pocket3_image_hd"), "qos") or image_qos
            low_qos = get_section(get_section(streams, "pocket3_image_low"), "qos") or image_qos
            state_qos = get_section(get_section(streams, "pocket3_state"), "qos") or {"reliability": "reliable", "depth": 10}
            self.image_pub = self.create_publisher(Image, "/sensors/pocket3/image_raw", qos_profile(image_qos)) if self.raw_enabled else None
            self.info_pub = self.create_publisher(CameraInfo, "/sensors/pocket3/camera_info", 10) if self.raw_enabled else None
            self.hd_image_pub = self.create_publisher(Image, "/sensors/pocket3/image_hd_raw", qos_profile(hd_qos)) if self.hd_enabled else None
            self.hd_info_pub = self.create_publisher(CameraInfo, "/sensors/pocket3/camera_info_hd", 10) if self.hd_enabled else None
            self.low_image_pub = self.create_publisher(Image, "/sensors/pocket3/image_low_raw", qos_profile(low_qos)) if self.low_enabled else None
            self.low_info_pub = self.create_publisher(CameraInfo, "/sensors/pocket3/camera_info_low", 10) if self.low_enabled else None
            self.state_pub = self.create_publisher(Pocket3State, "/sensors/pocket3/state", qos_profile(state_qos))
            self.status = StatusPublisher(self, "sensor_hub/pocket3", "/sensors/pocket3/status", "pocket3")
            self._control_service = self.create_service(SetPocket3Control, "/sensors/pocket3/set_control",
                                                        self._set_control, callback_group=self._groups[0])
            self._image_timer = self.create_timer(1.0 / self.publish_fps, self._publish_latest,
                                                  callback_group=self._groups[1]) if self.raw_enabled else None
            # A common scheduler selects one source frame for channels due on
            # the same tick. Packing remains low frequency, independently of
            # the raw publisher, and capture continues draining the device.
            self._lowrate_timer = self.create_timer(1.0 / self.capture_fps, self._publish_lowrate,
                                                    callback_group=self._groups[4]) if self.hd_enabled or self.low_enabled else None
            self._state_timer = self.create_timer(1.0 / self.status_poll_hz, self._publish_state,
                                                  callback_group=self._groups[2])
            self._status_timer = self.create_timer(1.0, self._publish_status, callback_group=self._groups[3])
            cv2.setNumThreads(1)
            self._capture_thread = threading.Thread(target=self._capture_loop, name="pocket3-capture", daemon=True)
            self._poll_thread = threading.Thread(target=self._poll_controls, name="pocket3-state", daemon=True)
            self._roll_thread = threading.Thread(target=self._poll_roll, name="pocket3-roll", daemon=True)
            self._capture_thread.start()
            self._poll_thread.start()
            self._roll_thread.start()
        except Exception:
            self._stop.set()
            for worker in (self._roll_thread, self._poll_thread, self._capture_thread):
                if worker is not None and worker.is_alive():
                    worker.join(timeout=3.0)
            super().destroy_node()
            raise

    def _lock_device(self):
        # Resolve the stable by-id path so aliases of the same /dev/videoN share
        # one lock. The lock is held across capture and all control operations.
        key = hashlib.sha256(os.path.realpath(self.device_path).encode("utf-8")).hexdigest()[:24]
        path = "/tmp/sensor_hub-pocket3-%s.lock" % key
        fd = os.open(path, os.O_CREAT | os.O_RDWR | getattr(os, "O_CLOEXEC", 0)
                     | getattr(os, "O_NOFOLLOW", 0), 0o600)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except Exception:
            os.close(fd)
            raise RuntimeError("Pocket 3 is already owned by another sensor_hub node")
        return fd

    def _capture_loop(self):
        while not self._stop.is_set():
            camera, device, lock_fd = None, None, None
            try:
                self._reconnect.clear()
                with self._state_lock:
                    self._phase = "starting"
                    self._capture_started = time.monotonic()
                    self._latest_frame = None
                    self._image_error = ""
                lock_fd = self._lock_device()
                device = Pocket3Device(self.device_path).open()
                controls = device.describe_controls()
                with self._device_lock:
                    self._device = device
                    with self._state_lock:
                        self._controls = controls
                        self._connected = True
                        self._roll_generation += 1
                        self._roll_packet = {}
                        self._last_roll_read = None
                        self._roll_error = "waiting for roll helper readback"
                        self._state_error = "waiting for device readback"
                if not self.image_enabled:
                    while not self._stop.wait(0.1) and not self._reconnect.is_set():
                        pass
                    if self._stop.is_set():
                        break
                    raise RuntimeError("Reopening Pocket 3 after control read failure")
                camera = cv2.VideoCapture(self.device_path, cv2.CAP_V4L2)
                if not camera.isOpened():
                    raise RuntimeError("Could not open Pocket 3 UVC video")
                camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.capture_width)
                camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.capture_height)
                camera.set(cv2.CAP_PROP_FPS, self.capture_fps)
                camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                negotiated = {"width": camera.get(cv2.CAP_PROP_FRAME_WIDTH),
                              "height": camera.get(cv2.CAP_PROP_FRAME_HEIGHT),
                              "fps": camera.get(cv2.CAP_PROP_FPS),
                              "fourcc": int(camera.get(cv2.CAP_PROP_FOURCC))}
                if (int(negotiated["width"]), int(negotiated["height"])) != (self.capture_width, self.capture_height):
                    raise RuntimeError("Pocket 3 negotiated unexpected image dimensions: %s" % negotiated)
                with self._state_lock:
                    self._negotiated_capture = negotiated
                    self._phase = "waiting"
                while not self._stop.is_set() and not self._reconnect.is_set():
                    ok, frame = camera.read()
                    receive_ns, receive_mono = time.time_ns(), time.monotonic()
                    if not ok or frame is None:
                        raise RuntimeError("Pocket 3 video read failed")
                    if frame.dtype != np.uint8 or frame.shape != (self.capture_height, self.capture_width, 3):
                        raise RuntimeError("Unexpected Pocket 3 BGR frame shape or dtype")
                    owned = np.ascontiguousarray(frame).copy()
                    with self._state_lock:
                        self._frame_sequence += 1
                        self._captured_count += 1
                        self._capture_times.append(receive_mono)
                        self._latest_frame = (self._frame_sequence, receive_ns, receive_mono, owned)
                        self._phase = "receiving"
                        self._image_error = ""
            except Exception as error:
                if not self._stop.is_set():
                    with self._state_lock:
                        self._phase = "reconnecting"
                        self._image_error = str(error)
                    self.get_logger().warning("Pocket 3 unavailable: %s" % error)
            finally:
                self._close_session(camera, device, lock_fd)
            self._stop.wait(self.reconnect_seconds)

    def _close_session(self, camera, device, lock_fd):
        # Only the capture worker releases VideoCapture. A failed release must
        # not leave control state valid or retain the interprocess ownership.
        errors = []
        try:
            try:
                if camera is not None:
                    camera.release()
            except Exception as error:
                errors.append("video release: %s" % error)
        finally:
            try:
                with self._device_lock:
                    if self._device is device:
                        self._device = None
                    try:
                        if device is not None:
                            device.close()
                    except Exception as error:
                        errors.append("control close: %s" % error)
                    finally:
                        with self._state_lock:
                            self._connected = False
                            self._roll_generation = getattr(self, "_roll_generation", 0) + 1
                            self._roll_packet = {}
                            self._last_roll_read = None
                            self._roll_error = "stopped" if self._stop.is_set() else "device disconnected"
                            self._latest_frame = None
                            self._state_error = "stopped" if self._stop.is_set() else "device disconnected"
            finally:
                try:
                    if lock_fd is not None:
                        os.close(lock_fd)
                except Exception as error:
                    errors.append("ownership lock close: %s" % error)
        if errors:
            message = "Pocket 3 cleanup failed: " + "; ".join(errors)
            with self._state_lock:
                self._image_error = message
            try:
                self.get_logger().warning(message)
            except Exception:
                pass

    def _poll_controls(self):
        failures = 0
        while not self._stop.is_set():
            begin = time.monotonic()
            try:
                with self._device_lock:
                    if self._device is None:
                        values = None
                    else:
                        controls = self._device.describe_controls()
                        values = {name: spec["value"] for name, spec in controls.items()
                                  if spec.get("value") is not None}
                    if values is not None:
                        missing = set(CONTROL_NAMES.values()).difference(values)
                        if missing:
                            raise RuntimeError("Pocket 3 controls unavailable: " + ", ".join(sorted(missing)))
                        receive_ns, receive_mono = time.time_ns(), time.monotonic()
                        with self._state_lock:
                            self._state_values = values
                            self._controls = controls
                            self._last_state_read = receive_mono
                            self._last_state_read_ns = receive_ns
                            self._state_read_count += 1
                            self._state_error = ""
                            if not self.image_enabled:
                                self._phase = "receiving_state"
                        failures = 0
            except Exception as error:
                failures += 1
                with self._state_lock:
                    self._state_error = str(error)
                if failures >= 3:
                    self._reconnect.set()
            self._stop.wait(max(0.0, 1.0 / self.status_poll_hz - (time.monotonic() - begin)))

    def _poll_roll(self):
        # A helper USB request may time out independently. It must never hold
        # the control lock or stop the pan/tilt/zoom and image workers.
        while not self._stop.is_set():
            begin = time.monotonic()
            with self._state_lock:
                connected, generation = self._connected, self._roll_generation
            packet, error = None, "device disconnected"
            if connected:
                try:
                    packet = self._roll_reader.read()
                    error = ""
                except Exception as failure:
                    error = str(failure)
            with self._state_lock:
                if generation == self._roll_generation and self._connected:
                    self._roll_packet = packet or {}
                    self._last_roll_read = time.monotonic() if packet is not None else None
                    self._roll_error = error
            self._stop.wait(max(0.0, 1.0 / self.status_poll_hz - (time.monotonic() - begin)))

    def _publish_latest(self):
        if not getattr(self, "raw_enabled", True):
            return
        with self._state_lock:
            latest = self._latest_frame
            previous = self._published_sequence
        if latest is None or self._stop.is_set():
            return
        sequence, receive_ns, receive_mono, frame = latest
        if sequence == previous:
            return
        if time.monotonic() - receive_mono > self.frame_timeout:
            self._reconnect.set()
            return
        if (frame.shape[1], frame.shape[0]) != (self.width, self.height):
            frame = cv2.resize(frame, (self.width, self.height), interpolation=cv2.INTER_AREA)
        image = Image()
        _stamp(image, receive_ns)
        image.header.frame_id = self.frame_id
        image.height, image.width = self.height, self.width
        image.encoding, image.is_bigendian, image.step = "bgr8", 0, self.width * 3
        image.data = array("B", np.ascontiguousarray(frame).tobytes())
        info = CameraInfo()
        info.header = image.header
        info.width, info.height = self.width, self.height
        # The selected video mode has not been calibrated. K[0] remains zero.
        info.distortion_model = ""
        try:
            self.image_pub.publish(image)
            self.info_pub.publish(info)
        except Exception as error:
            with self._state_lock:
                self._image_error = "ROS image publish failed: %s" % error
            return
        now = time.monotonic()
        with self._state_lock:
            self._published_sequence = sequence
            self._published_count += 1
            self._last_publish = now
            self._last_publish_timestamp_ns = time.time_ns()
            self._publish_times.append(now)

    def _publish_lowrate(self):
        if self._stop.is_set():
            return
        now = time.monotonic()
        with self._state_lock:
            due = []
            for prefix in ("hd", "low"):
                if not getattr(self, prefix + "_enabled", False):
                    continue
                deadline = getattr(self, "_" + prefix + "_next_publish")
                if deadline is None or now >= deadline:
                    due.append((prefix, deadline, getattr(self, "_" + prefix + "_published_sequence")))
            latest = self._latest_frame
        if not due or latest is None:
            return
        sequence, receive_ns, receive_mono, source_frame = latest
        if now - receive_mono > self.frame_timeout:
            self._reconnect.set()
            return
        # Both channels receive this immutable capture snapshot and its source
        # timestamp, even if another source frame arrives while resizing.
        for prefix, deadline, previous in due:
            if sequence == previous or self._stop.is_set():
                continue
            try:
                width, height = getattr(self, prefix + "_width"), getattr(self, prefix + "_height")
                frame = source_frame
                if (frame.shape[1], frame.shape[0]) != (width, height):
                    frame = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)
                image = Image()
                _stamp(image, receive_ns)
                image.header.frame_id = self.frame_id
                image.height, image.width = height, width
                image.encoding, image.is_bigendian, image.step = "bgr8", 0, width * 3
                image.data = array("B", np.ascontiguousarray(frame).tobytes())
                info = CameraInfo()
                info.header = image.header
                info.width, info.height = width, height
                info.distortion_model = ""
                getattr(self, prefix + "_image_pub").publish(image)
                getattr(self, prefix + "_info_pub").publish(info)
            except Exception as error:
                with self._state_lock:
                    setattr(self, "_" + prefix + "_image_error", "ROS image publish failed: %s" % error)
                continue
            completed = time.monotonic()
            period = 1.0 / getattr(self, prefix + "_publish_fps")
            next_deadline = now + period if deadline is None else deadline + period
            if next_deadline <= now:
                # Skip missed slots, without replaying historical frames.
                next_deadline += (math.floor((now - next_deadline) / period) + 1) * period
            with self._state_lock:
                setattr(self, "_" + prefix + "_published_sequence", sequence)
                setattr(self, "_" + prefix + "_published_count", getattr(self, "_" + prefix + "_published_count") + 1)
                setattr(self, "_" + prefix + "_last_publish", completed)
                setattr(self, "_" + prefix + "_last_publish_timestamp_ns", time.time_ns())
                setattr(self, "_" + prefix + "_next_publish", next_deadline)
                setattr(self, "_" + prefix + "_image_error", "")

    def _publish_state(self):
        now = time.monotonic()
        with self._state_lock:
            connected, values, controls = self._connected, dict(self._state_values), dict(self._controls)
            error = self._state_error
            received, receive_ns = self._last_state_read, self._last_state_read_ns
            roll_packet = dict(getattr(self, "_roll_packet", {}))
            roll_received = getattr(self, "_last_roll_read", None)
            roll_error = getattr(self, "_roll_error", "roll helper unavailable")
        fresh = received is not None and now - received <= self.state_timeout
        valid = connected and fresh and not error and all(key in values for key in CONTROL_NAMES.values())
        message = Pocket3State()
        _stamp(message, receive_ns)
        message.header.frame_id = self.state_frame_id
        message.angle_reference = "device_uncalibrated"
        message.timestamp_source = "host_receive"
        message.connected, message.valid = connected, valid
        message.pan_valid = message.tilt_valid = message.zoom_valid = valid
        roll_age = None if not roll_packet else (time.time_ns() - roll_packet.get("host_time_ns", 0)) / 1e9
        message.roll_valid = bool(connected and roll_received is not None
                                  and now - roll_received <= self.state_timeout and not roll_error
                                  and roll_age is not None and -0.05 <= roll_age <= self.state_timeout)
        message.zoom_ratio_valid = False
        message.pan_rad = values.get("pan_absolute", 0) * RAW_TO_RAD if valid else math.nan
        message.tilt_rad = values.get("tilt_absolute", 0) * RAW_TO_RAD if valid else math.nan
        message.roll_rad = float(roll_packet["roll_rad"]) if message.roll_valid else math.nan
        message.zoom_ratio = math.nan
        # The raw fields have their own valid flags; zero is not a measurement
        # when that flag is false.
        message.pan_raw = int(values.get("pan_absolute", 0))
        message.tilt_raw = int(values.get("tilt_absolute", 0))
        message.zoom_raw = int(values.get("zoom_absolute", 0))
        for axis in ("pan", "tilt"):
            descriptor = controls.get(axis + "_absolute", {})
            for source, target in (("minimum", "min"), ("maximum", "max"), ("step", "step")):
                setattr(message, axis + "_" + target + "_rad", descriptor.get(source, 0) * RAW_TO_RAD)
            setattr(message, axis + "_writable", _writable(descriptor, valid))
        zoom = controls.get("zoom_absolute", {})
        message.zoom_min_raw = int(zoom.get("minimum", 0))
        message.zoom_max_raw = int(zoom.get("maximum", 0))
        message.zoom_step_raw = int(zoom.get("step", 0))
        message.zoom_writable = _writable(zoom, valid)
        message.last_error = error or ("state readback is stale" if not fresh else "")
        if not self._stop.is_set():
            self.state_pub.publish(message)

    def _set_control(self, request, response):
        response.success, response.feedback_valid = False, False
        response.applied_value = response.current_value = math.nan
        try:
            if self._stop.is_set():
                raise RuntimeError("Pocket 3 node is stopping")
            if request.control not in CONTROL_NAMES:
                raise ValueError("control must be pan, tilt, or zoom_raw")
            value = float(request.value)
            if not math.isfinite(value):
                raise ValueError("control value must be finite")
            name = CONTROL_NAMES[request.control]
            with self._device_lock:
                device = self._device
                if device is None:
                    raise RuntimeError("Pocket 3 is disconnected")
                descriptor = device.describe_controls().get(name)
                if descriptor is None:
                    raise ValueError("Control is not exposed by this device")
                if request.control == "zoom_raw":
                    if not value.is_integer():
                        raise ValueError("zoom_raw must be an integer in the reported native range")
                    raw = int(value)
                else:
                    if not descriptor["minimum"] * RAW_TO_RAD <= value <= descriptor["maximum"] * RAW_TO_RAD:
                        raise ValueError("Requested angle is outside the native device range")
                    raw = int(round(value / RAW_TO_RAD))
                # set_control rejects invalid ranges/flags and quantizes native
                # steps. Its result is the accepted target, never feedback.
                if self._stop.is_set():
                    raise RuntimeError("Pocket 3 node is stopping")
                applied = device.set_control(name, raw)
                response.success = True
                response.applied_value = float(applied) if request.control == "zoom_raw" else applied * RAW_TO_RAD
                response.message = "USB command accepted; physical arrival is not confirmed"
                with self._state_lock:
                    self._control_command_count += 1
                    self._last_command = "%s=%s" % (request.control, response.applied_value)
                try:
                    readback = device.get_control(name)
                    response.current_value = float(readback) if request.control == "zoom_raw" else readback * RAW_TO_RAD
                    response.feedback_valid = True
                except Exception as error:
                    response.message += "; immediate feedback unavailable: %s" % error
        except Exception as error:
            response.message = str(error)
        return response

    def _publish_status(self):
        now = time.monotonic()
        with self._state_lock:
            published, received = self._last_publish, self._last_state_read
            frame = self._latest_frame
            phase, image_error, state_error = self._phase, self._image_error, self._state_error
            connected, started = self._connected, self._capture_started
            age = None if published is None else max(0.0, now - published)
            state_age = None if received is None else max(0.0, now - received)
            capture_age = None if frame is None else max(0.0, now - frame[2])
            active_output_ages = {}
            missing_outputs, stale_outputs = [], []
            if getattr(self, "raw_enabled", self.image_enabled):
                active_output_ages["raw"] = age
                if published is None:
                    missing_outputs.append("raw")
                elif age > max(self.frame_timeout, 2.0 / self.publish_fps):
                    stale_outputs.append("raw")
            channel_values = {}
            for prefix in ("hd", "low"):
                enabled = getattr(self, prefix + "_enabled", False)
                last = getattr(self, "_" + prefix + "_last_publish", None)
                channel_age = None if last is None else max(0.0, now - last)
                channel_fps = getattr(self, prefix + "_publish_fps", 1.0)
                channel_error = getattr(self, "_" + prefix + "_image_error", "")
                channel_values.update({
                    prefix + "_enabled": enabled,
                    prefix + "_width": getattr(self, prefix + "_width", 1280 if prefix == "hd" else 640),
                    prefix + "_height": getattr(self, prefix + "_height", 720 if prefix == "hd" else 360),
                    prefix + "_configured_publish_fps": channel_fps,
                    prefix + "_published_count": getattr(self, "_" + prefix + "_published_count", 0),
                    prefix + "_published_sequence": getattr(self, "_" + prefix + "_published_sequence", 0),
                    prefix + "_last_publish_timestamp_ns": getattr(self, "_" + prefix + "_last_publish_timestamp_ns", None),
                    prefix + "_latest_age_seconds": channel_age,
                    prefix + "_image_error": channel_error,
                })
                if enabled:
                    active_output_ages[prefix] = channel_age
                    if last is None:
                        missing_outputs.append(prefix)
                    elif channel_age > max(self.frame_timeout, 2.0 / channel_fps):
                        stale_outputs.append(prefix)
                    if channel_error and not image_error:
                        image_error = prefix + ": " + channel_error
            roll_packet = dict(self._roll_packet)
            roll_received, roll_error = self._last_roll_read, self._roll_error
            roll_age = None if roll_received is None else max(0.0, now - roll_received)
            roll_sample_age = None if not roll_packet else (time.time_ns() - roll_packet.get("host_time_ns", 0)) / 1e9
            roll_available = bool(connected and roll_received is not None and roll_age <= self.state_timeout
                                  and roll_sample_age is not None and -0.05 <= roll_sample_age <= self.state_timeout
                                  and not roll_error)
            values = status_values(
                device=self.device_path, connected=connected, phase=phase,
                width=self.width, height=self.height, image_enabled=self.image_enabled,
                raw_enabled=getattr(self, "raw_enabled", self.image_enabled),
                active_output_ages=active_output_ages,
                capture_width=self.capture_width, capture_height=self.capture_height,
                configured_fps=self.capture_fps, configured_publish_fps=self.publish_fps,
                status_poll_hz=self.status_poll_hz,
                captured_count=self._captured_count, published_count=self._published_count,
                frame_sequence=self._frame_sequence, published_sequence=self._published_sequence,
                latest_age_seconds=age, last_publish_timestamp_ns=self._last_publish_timestamp_ns,
                capture_latest_age_seconds=capture_age, state_latest_age_seconds=state_age,
                state_last_read_timestamp_ns=self._last_state_read_ns,
                state_read_count=self._state_read_count,
                capture_fps_measured=_rate(self._capture_times), publish_fps_measured=_rate(self._publish_times),
                negotiated_capture=self._negotiated_capture,
                image_error=image_error, state_error=state_error,
                last_error=image_error or state_error, control_command_count=self._control_command_count,
                last_command=self._last_command, camera_info_calibrated=False,
                angle_reference="device_uncalibrated", timestamp_source="host_receive",
                roll_available=roll_available, roll_helper_path=self.roll_helper_path,
                roll_error=roll_error or ("roll helper readback is stale" if not roll_available else ""),
                roll_source="uvc_roll_absolute_read_only_helper", roll_raw=roll_packet.get("roll_raw"),
                roll_minimum_raw=roll_packet.get("minimum"), roll_maximum_raw=roll_packet.get("maximum"),
                roll_resolution_raw=roll_packet.get("resolution"), roll_read_timestamp_ns=roll_packet.get("host_time_ns"),
                roll_latest_age_seconds=roll_age, zoom_ratio_calibrated=False)
            values.update(status_values(**channel_values))
        message, level = "receiving", DiagnosticStatus.OK
        if self._stop.is_set():
            message, level = "stopped", DiagnosticStatus.WARN
        elif image_error or (connected and state_error):
            message, level = "unavailable: " + (image_error or state_error), DiagnosticStatus.ERROR
        elif not connected or missing_outputs or received is None:
            timed_out = now - started > self.startup_timeout
            message = "timed out waiting for Pocket 3" if timed_out else "waiting for Pocket 3"
            level = DiagnosticStatus.ERROR if timed_out else DiagnosticStatus.WARN
        elif self.image_enabled and (capture_age is None or capture_age > self.frame_timeout):
            message, level = "Pocket 3 image stream is stale", DiagnosticStatus.ERROR
            self._reconnect.set()
        elif stale_outputs:
            message, level = "Pocket 3 image outputs are stale: " + ", ".join(stale_outputs), DiagnosticStatus.ERROR
        elif state_age is None or state_age > self.state_timeout:
            message, level = "Pocket 3 state readback is stale", DiagnosticStatus.ERROR
            self._reconnect.set()
        self.status.set(message, level, values)
        self.status.publish()

    def destroy_node(self):
        if self._destroyed:
            return False
        self._destroyed = True
        self._stop.set()
        for timer in (self._image_timer, self._lowrate_timer, self._state_timer, self._status_timer):
            if timer is not None:
                timer.cancel()
        for worker in (self._roll_thread, self._poll_thread, self._capture_thread):
            if worker is not None and worker.is_alive():
                worker.join(timeout=4.0)
                if worker.is_alive():
                    self.get_logger().warning("Pocket 3 worker is still waiting for a device I/O; process exit releases it")
        return super().destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    node, executor = None, None
    rclpy.init(args=ros_args)
    try:
        node = Pocket3Node(parsed.config)
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
