"""DJI Osmo Pocket 4 capture, gimbal readback and view control (UVC webcam mode).

Independent of the Pocket 3 node. Capture drains the camera continuously but
decodes a frame only when an output channel is due, so the 1080p MJPG stream
costs a decode at the publish rate, not at 30 fps. Two outputs are published:
an HD channel (default 1920x1080) and a low channel (default 640x360).

Gimbal angles are exposed in a robot-facing convention: pan > 0 looks left,
tilt > 0 looks up, 0/0 is the installed forward direction. The sign and zero of
each axis are configuration values measured on the mounted camera. When the
camera exposes no UVC zoom control, zoom is applied digitally to the outputs.
All stamps are host receive times.
"""
from __future__ import annotations

import argparse
from array import array
import fcntl
import hashlib
import math
import os
import threading
import time
from typing import Dict, Optional

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from sensor_hub_msgs.msg import Pocket4State
from sensor_hub_msgs.srv import SetPocket4View

from .config import active_streams, get_section
from .node_utils import StatusPublisher, declare_config, qos_profile, status_values
from .pocket4_device import Pocket4Device, find_pocket4_device
from .pocket4_view import ViewCalibration, clamp, digital_zoom


def _stamp(message, receive_ns):
    message.header.stamp.sec = int(receive_ns // 1000000000)
    message.header.stamp.nanosec = int(receive_ns % 1000000000)


class Pocket4Node(Node):
    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("pocket4_node")
        self._stop = threading.Event()
        self._reconnect = threading.Event()
        self._state_lock = threading.Lock()
        self._device_lock = threading.Lock()
        self._device: Optional[Pocket4Device] = None
        self._capture_thread = self._poll_thread = None
        self._destroyed = False
        try:
            config = declare_config(self, config_path)
            settings = get_section(config, "pocket4")
            self.configured_device = os.path.expanduser(str(settings.get("device", "auto")))
            self.device_path = ""
            self.fourcc = str(settings.get("fourcc", "MJPG"))
            self.capture_width = int(settings.get("capture_width", 1920))
            self.capture_height = int(settings.get("capture_height", 1080))
            self.capture_fps = float(settings.get("capture_fps", 30.0))
            self.hd_width = int(settings.get("hd_width", 1920))
            self.hd_height = int(settings.get("hd_height", 1080))
            self.hd_publish_fps = float(settings.get("hd_publish_fps", 1.0))
            self.low_width = int(settings.get("low_width", 640))
            self.low_height = int(settings.get("low_height", 360))
            self.low_publish_fps = float(settings.get("low_publish_fps", 2.0))
            self.status_poll_hz = float(settings.get("status_poll_hz", 5.0))
            self.frame_id = str(settings.get("frame_id", "pocket4_camera_optical_frame"))
            self.state_frame_id = str(settings.get("state_frame_id", "pocket4_device_frame"))
            self.reconnect_seconds = float(settings.get("reconnect_seconds", 2.0))
            self.startup_timeout = float(settings.get("startup_timeout_sec", 15.0))
            self.frame_timeout = float(settings.get("frame_timeout_sec", 3.0))
            self.state_timeout = float(settings.get("state_timeout_sec", 2.0))
            self.calibration = ViewCalibration(
                pan_sign=float(settings.get("pan_sign", -1.0)), tilt_sign=float(settings.get("tilt_sign", 1.0)),
                pan_zero_deg=float(settings.get("pan_zero_deg", 0.0)),
                tilt_zero_deg=float(settings.get("tilt_zero_deg", 0.0)),
                zoom_raw_per_ratio=float(settings.get("zoom_raw_per_ratio", 100.0)),
                hfov_deg=float(settings.get("hfov_deg", 80.0)),
                digital_zoom_max=float(settings.get("digital_zoom_max", 4.0)))
            self.calibration.validate()
            for name in ("capture_fps", "hd_publish_fps", "low_publish_fps", "status_poll_hz",
                         "reconnect_seconds", "startup_timeout", "frame_timeout", "state_timeout"):
                value = getattr(self, name)
                if not math.isfinite(value) or value <= 0:
                    raise ValueError("pocket4.%s must be finite and positive" % name)
            if min(self.capture_width, self.capture_height, self.hd_width, self.hd_height,
                   self.low_width, self.low_height) <= 0:
                raise ValueError("pocket4 image sizes must be positive")
            if max(self.hd_publish_fps, self.low_publish_fps) > self.capture_fps:
                raise ValueError("pocket4 output FPS cannot exceed capture_fps")
            if len(self.fourcc) != 4:
                raise ValueError("pocket4.fourcc must have four characters")
            enabled = active_streams(config)
            self.hd_enabled = "streams" not in config or "pocket4_image_hd" in enabled
            self.low_enabled = "streams" not in config or "pocket4_image_low" in enabled
            if not (self.hd_enabled or self.low_enabled):
                raise ValueError("enable pocket4_image_hd or pocket4_image_low")
            streams, qoses = get_section(config, "streams"), get_section(config, "qos")
            image_qos = qoses.get("image", {"reliability": "reliable", "depth": 2})
            hd_qos = get_section(get_section(streams, "pocket4_image_hd"), "qos") or image_qos
            low_qos = get_section(get_section(streams, "pocket4_image_low"), "qos") or image_qos
            state_qos = get_section(get_section(streams, "pocket4_state"), "qos") or {"reliability": "reliable", "depth": 10}

            self._latest_frame = None  # (sequence, receive_ns, receive_mono, bgr)
            self._frame_sequence = self._grabbed_count = self._decoded_count = 0
            self._next_decode = 0.0
            self._channels: Dict[str, Dict] = {}
            for prefix in ("hd", "low"):
                self._channels[prefix] = {"enabled": getattr(self, prefix + "_enabled"),
                                          "width": getattr(self, prefix + "_width"),
                                          "height": getattr(self, prefix + "_height"),
                                          "fps": getattr(self, prefix + "_publish_fps"),
                                          "next": None, "sequence": 0, "count": 0, "last": None, "error": ""}
            self._controls: Dict[str, Dict] = {}
            self._last_state_read = None
            self._last_state_read_ns = 0
            self._digital_zoom = 1.0
            self._connected = False
            self._phase = "starting"
            self._image_error = ""
            self._state_error = "waiting for first device readback"
            self._capture_started = time.monotonic()
            self._negotiated = {}
            self._command_count = 0
            self._last_command = ""

            self._groups = [MutuallyExclusiveCallbackGroup() for _ in range(4)]
            self.hd_image_pub = self.create_publisher(Image, "/sensors/pocket4/image_hd_raw", qos_profile(hd_qos)) if self.hd_enabled else None
            self.hd_info_pub = self.create_publisher(CameraInfo, "/sensors/pocket4/camera_info_hd", 10) if self.hd_enabled else None
            self.low_image_pub = self.create_publisher(Image, "/sensors/pocket4/image_low_raw", qos_profile(low_qos)) if self.low_enabled else None
            self.low_info_pub = self.create_publisher(CameraInfo, "/sensors/pocket4/camera_info_low", 10) if self.low_enabled else None
            self.state_pub = self.create_publisher(Pocket4State, "/sensors/pocket4/state", qos_profile(state_qos))
            self.status = StatusPublisher(self, "sensor_hub/pocket4", "/sensors/pocket4/status", "pocket4")
            self._view_service = self.create_service(SetPocket4View, "/sensors/pocket4/set_view",
                                                      self._set_view, callback_group=self._groups[0])
            fastest = max(self.hd_publish_fps if self.hd_enabled else 0.0,
                          self.low_publish_fps if self.low_enabled else 0.0)
            self._publish_timer = self.create_timer(1.0 / (2.0 * fastest), self._publish_images,
                                                    callback_group=self._groups[1])
            self._state_timer = self.create_timer(1.0 / self.status_poll_hz, self._publish_state,
                                                  callback_group=self._groups[2])
            self._status_timer = self.create_timer(1.0, self._publish_status, callback_group=self._groups[3])
            self._decode_period = 1.0 / fastest
            cv2.setNumThreads(1)
            self._capture_thread = threading.Thread(target=self._capture_loop, name="pocket4-capture", daemon=True)
            self._poll_thread = threading.Thread(target=self._poll_controls, name="pocket4-state", daemon=True)
            self._capture_thread.start()
            self._poll_thread.start()
        except Exception:
            self._stop.set()
            for worker in (self._poll_thread, self._capture_thread):
                if worker is not None and worker.is_alive():
                    worker.join(timeout=3.0)
            super().destroy_node()
            raise

    # ---- device session ------------------------------------------------------------
    def _resolve_device(self) -> str:
        if self.configured_device.lower() != "auto":
            return self.configured_device
        found = find_pocket4_device()
        if found is None:
            raise RuntimeError("Osmo Pocket 4 not found; power it on and select Webcam on its screen")
        return found

    @staticmethod
    def _lock_device(path: str) -> int:
        key = hashlib.sha256(os.path.realpath(path).encode("utf-8")).hexdigest()[:24]
        fd = os.open("/tmp/sensor_hub-pocket4-%s.lock" % key,
                     os.O_CREAT | os.O_RDWR | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0), 0o600)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except Exception:
            os.close(fd)
            raise RuntimeError("Pocket 4 is already owned by another sensor_hub node")
        return fd

    def _capture_loop(self):
        while not self._stop.is_set():
            camera = device = lock_fd = None
            try:
                self._reconnect.clear()
                with self._state_lock:
                    self._phase = "starting"
                    self._capture_started = time.monotonic()
                    self._latest_frame = None
                path = self._resolve_device()
                lock_fd = self._lock_device(path)
                device = Pocket4Device(path).open()
                controls = device.describe_controls()
                with self._device_lock:
                    self._device = device
                    with self._state_lock:
                        self.device_path = path
                        self._controls = controls
                        self._connected = True
                        self._state_error = "waiting for device readback"
                camera = cv2.VideoCapture(path, cv2.CAP_V4L2)
                if not camera.isOpened():
                    raise RuntimeError("Could not open Pocket 4 UVC video at " + path)
                camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
                camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.capture_width)
                camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.capture_height)
                camera.set(cv2.CAP_PROP_FPS, self.capture_fps)
                camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                negotiated = {"width": int(camera.get(cv2.CAP_PROP_FRAME_WIDTH)),
                              "height": int(camera.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                              "fps": camera.get(cv2.CAP_PROP_FPS),
                              "fourcc": int(camera.get(cv2.CAP_PROP_FOURCC))}
                if (negotiated["width"], negotiated["height"]) != (self.capture_width, self.capture_height):
                    raise RuntimeError("Pocket 4 negotiated unexpected image size: %s" % negotiated)
                with self._state_lock:
                    self._negotiated = negotiated
                    self._phase = "waiting"
                while not self._stop.is_set() and not self._reconnect.is_set():
                    if not camera.grab():
                        raise RuntimeError("Pocket 4 video grab failed")
                    receive_ns, receive_mono = time.time_ns(), time.monotonic()
                    self._grabbed_count += 1
                    if receive_mono < self._next_decode:
                        continue  # Drained without decoding.
                    ok, frame = camera.retrieve()
                    if not ok or frame is None:
                        raise RuntimeError("Pocket 4 video decode failed")
                    if frame.dtype != np.uint8 or frame.shape != (self.capture_height, self.capture_width, 3):
                        raise RuntimeError("Unexpected Pocket 4 frame shape %s" % (frame.shape,))
                    self._next_decode = receive_mono + self._decode_period * 0.9
                    with self._state_lock:
                        self._frame_sequence += 1
                        self._decoded_count += 1
                        self._latest_frame = (self._frame_sequence, receive_ns, receive_mono,
                                              np.ascontiguousarray(frame).copy())
                        self._phase = "receiving"
                        self._image_error = ""
                    self._last_logged_error = None
            except Exception as error:
                if not self._stop.is_set():
                    with self._state_lock:
                        self._phase = "reconnecting"
                        self._image_error = str(error)
                    # Log a repeated reconnect failure once, not every reconnect period.
                    if str(error) != getattr(self, "_last_logged_error", None):
                        self._last_logged_error = str(error)
                        self.get_logger().warning("Pocket 4 unavailable: %s" % error)
            finally:
                self._close_session(camera, device, lock_fd)
            self._stop.wait(self.reconnect_seconds)

    def _close_session(self, camera, device, lock_fd):
        errors = []
        try:
            if camera is not None:
                camera.release()
        except Exception as error:
            errors.append("video release: %s" % error)
        with self._device_lock:
            if self._device is device:
                self._device = None
            try:
                if device is not None:
                    device.close()
            except Exception as error:
                errors.append("control close: %s" % error)
            with self._state_lock:
                self._connected = False
                self._latest_frame = None
                self._state_error = "stopped" if self._stop.is_set() else "device disconnected"
        try:
            if lock_fd is not None:
                os.close(lock_fd)
        except Exception as error:
            errors.append("ownership lock close: %s" % error)
        if errors:
            with self._state_lock:
                self._image_error = "Pocket 4 cleanup failed: " + "; ".join(errors)

    def _poll_controls(self):
        failures = 0
        while not self._stop.is_set():
            begin = time.monotonic()
            try:
                with self._device_lock:
                    controls = None if self._device is None else self._device.describe_controls()
                if controls is not None:
                    missing = {"pan_absolute", "tilt_absolute"}.difference(
                        name for name, spec in controls.items() if spec.get("value") is not None)
                    if missing:
                        raise RuntimeError("Pocket 4 gimbal controls unavailable: " + ", ".join(sorted(missing)))
                    with self._state_lock:
                        self._controls = controls
                        self._last_state_read = time.monotonic()
                        self._last_state_read_ns = time.time_ns()
                        self._state_error = ""
                    failures = 0
            except Exception as error:
                failures += 1
                with self._state_lock:
                    self._state_error = str(error)
                if failures >= 3:
                    self._reconnect.set()
            self._stop.wait(max(0.0, 1.0 / self.status_poll_hz - (time.monotonic() - begin)))

    # ---- view model ------------------------------------------------------------------
    def _view(self, controls: Dict[str, Dict], digital: float) -> Dict:
        """Robot-facing angles, ranges and zoom from one control snapshot."""
        cal = self.calibration
        view = {"pan_deg": math.nan, "tilt_deg": math.nan, "pan_range": (math.nan, math.nan),
                "tilt_range": (math.nan, math.nan), "pan_writable": False, "tilt_writable": False}
        for axis in ("pan", "tilt"):
            spec = controls.get(axis + "_absolute")
            if spec:
                if spec.get("value") is not None:
                    view[axis + "_deg"] = cal.angle(axis, spec["value"])
                view[axis + "_range"] = cal.angle_range(axis, spec["minimum"], spec["maximum"])
                view[axis + "_writable"] = bool(spec.get("writable"))
        zoom = controls.get("zoom_absolute")
        if zoom and zoom.get("writable") and zoom.get("value") is not None and zoom["maximum"] > zoom["minimum"]:
            view.update(zoom_source="device", zoom_ratio=zoom["value"] / cal.zoom_raw_per_ratio,
                        zoom_range=(zoom["minimum"] / cal.zoom_raw_per_ratio, zoom["maximum"] / cal.zoom_raw_per_ratio),
                        zoom_writable=True)
        else:
            view.update(zoom_source="digital", zoom_ratio=digital, zoom_range=(1.0, cal.digital_zoom_max),
                        zoom_writable=True)
        view["hfov_deg"] = cal.hfov_at(view["zoom_ratio"])
        return view

    def _set_view(self, request, response):
        response.success, response.clamped = False, False
        response.pan_deg = response.tilt_deg = response.zoom_ratio = math.nan
        try:
            if self._stop.is_set():
                raise RuntimeError("Pocket 4 node is stopping")
            targets = {"pan": request.pan_deg, "tilt": request.tilt_deg, "zoom": request.zoom_ratio}
            if all(math.isnan(value) for value in targets.values()):
                raise ValueError("set at least one of pan_deg, tilt_deg, zoom_ratio")
            if any(math.isinf(value) for value in targets.values()):
                raise ValueError("view targets must be finite or NaN")
            applied = []
            with self._device_lock:
                device = self._device
                if device is None:
                    raise RuntimeError("Pocket 4 is disconnected")
                controls = device.describe_controls()
                with self._state_lock:
                    digital = self._digital_zoom
                view = self._view(controls, digital)
                for axis in ("pan", "tilt"):
                    value = targets[axis]
                    if math.isnan(value):
                        continue
                    if not view[axis + "_writable"]:
                        raise RuntimeError("Pocket 4 %s control is not writable" % axis)
                    low, high = view[axis + "_range"]
                    value, was_clamped = clamp(value, low, high)
                    raw = device.set_control(axis + "_absolute", self.calibration.raw(axis, value))
                    setattr(response, axis + "_deg", self.calibration.angle(axis, raw))
                    response.clamped = response.clamped or was_clamped
                    applied.append("%s=%.2f" % (axis, getattr(response, axis + "_deg")))
                value = targets["zoom"]
                if not math.isnan(value):
                    low, high = view["zoom_range"]
                    value, was_clamped = clamp(value, low, high)
                    if view["zoom_source"] == "device":
                        raw = device.set_control("zoom_absolute",
                                                 int(round(value * self.calibration.zoom_raw_per_ratio)))
                        response.zoom_ratio = raw / self.calibration.zoom_raw_per_ratio
                    else:
                        with self._state_lock:
                            self._digital_zoom = value
                        response.zoom_ratio = value
                    response.clamped = response.clamped or was_clamped
                    applied.append("zoom=%.2f" % response.zoom_ratio)
            response.success = True
            response.message = "accepted; gimbal arrival is not confirmed by this reply"
            with self._state_lock:
                self._command_count += 1
                self._last_command = ", ".join(applied)
        except Exception as error:
            response.message = str(error)
        return response

    # ---- outputs ---------------------------------------------------------------------
    def _publish_images(self):
        if self._stop.is_set():
            return
        now = time.monotonic()
        with self._state_lock:
            latest, digital = self._latest_frame, self._digital_zoom
            zoom_source = "digital" if not self._device_zoom_available() else "device"
            due = [prefix for prefix, channel in self._channels.items()
                   if channel["enabled"] and (channel["next"] is None or now >= channel["next"])]
        if latest is None or not due:
            return
        sequence, receive_ns, receive_mono, source = latest
        if now - receive_mono > self.frame_timeout:
            return
        if zoom_source == "digital":
            source = digital_zoom(source, digital)
        for prefix in due:
            channel = self._channels[prefix]
            if sequence == channel["sequence"]:
                continue
            try:
                width, height = channel["width"], channel["height"]
                frame = source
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
                getattr(self, prefix + "_image_pub").publish(image)
                getattr(self, prefix + "_info_pub").publish(info)
            except Exception as error:
                with self._state_lock:
                    channel["error"] = "ROS image publish failed: %s" % error
                continue
            period = 1.0 / channel["fps"]
            with self._state_lock:
                channel["next"] = now + period
                channel["sequence"] = sequence
                channel["count"] += 1
                channel["last"] = time.monotonic()
                channel["error"] = ""

    def _device_zoom_available(self) -> bool:
        zoom = self._controls.get("zoom_absolute")
        return bool(zoom and zoom.get("writable") and zoom.get("value") is not None and zoom["maximum"] > zoom["minimum"])

    def _publish_state(self):
        now = time.monotonic()
        with self._state_lock:
            connected, controls, digital = self._connected, dict(self._controls), self._digital_zoom
            error, received, receive_ns = self._state_error, self._last_state_read, self._last_state_read_ns
            path = self.device_path
        fresh = received is not None and now - received <= self.state_timeout
        view = self._view(controls, digital)
        message = Pocket4State()
        _stamp(message, receive_ns)
        message.header.frame_id = self.state_frame_id
        message.device = path
        message.connected = connected
        message.valid = bool(connected and fresh and not error
                             and math.isfinite(view["pan_deg"]) and math.isfinite(view["tilt_deg"]))
        message.pan_deg, message.tilt_deg = float(view["pan_deg"]), float(view["tilt_deg"])
        message.pan_min_deg, message.pan_max_deg = (float(v) for v in view["pan_range"])
        message.tilt_min_deg, message.tilt_max_deg = (float(v) for v in view["tilt_range"])
        message.zoom_ratio = float(view["zoom_ratio"])
        message.zoom_min_ratio, message.zoom_max_ratio = (float(v) for v in view["zoom_range"])
        message.zoom_source = view["zoom_source"]
        message.hfov_deg = float(view["hfov_deg"])
        message.pan_writable = bool(message.valid and view["pan_writable"])
        message.tilt_writable = bool(message.valid and view["tilt_writable"])
        message.zoom_writable = bool(message.valid and view["zoom_writable"])
        for axis in ("pan", "tilt", "zoom"):
            value = (controls.get(axis + "_absolute") or {}).get("value")
            setattr(message, axis + "_raw", int(value) if value is not None else 0)
        message.last_error = error or ("state readback is stale" if connected and not fresh else "")
        if not self._stop.is_set():
            self.state_pub.publish(message)

    def _publish_status(self):
        now = time.monotonic()
        with self._state_lock:
            frame = self._latest_frame
            capture_age = None if frame is None else now - frame[2]
            state_age = None if self._last_state_read is None else now - self._last_state_read
            values = status_values(
                device=self.device_path or self.configured_device, connected=self._connected, phase=self._phase,
                negotiated_capture=self._negotiated, grabbed_count=self._grabbed_count,
                decoded_count=self._decoded_count, capture_latest_age_seconds=capture_age,
                state_latest_age_seconds=state_age, image_error=self._image_error, state_error=self._state_error,
                digital_zoom=self._digital_zoom, control_command_count=self._command_count,
                last_command=self._last_command,
                **{prefix + "_" + key: channel[key] for prefix, channel in self._channels.items()
                   for key in ("enabled", "width", "height", "fps", "count", "error")})
            connected, started = self._connected, self._capture_started
            image_error, state_error = self._image_error, self._state_error
        message, level = "receiving", DiagnosticStatus.OK
        if self._stop.is_set():
            message, level = "stopped", DiagnosticStatus.WARN
        elif image_error or (connected and state_error):
            message, level = "unavailable: " + (image_error or state_error), DiagnosticStatus.ERROR
        elif not connected or capture_age is None:
            timed_out = now - started > self.startup_timeout
            message = "timed out waiting for Pocket 4" if timed_out else "waiting for Pocket 4"
            level = DiagnosticStatus.ERROR if timed_out else DiagnosticStatus.WARN
        elif capture_age > self.frame_timeout:
            message, level = "Pocket 4 image stream is stale", DiagnosticStatus.ERROR
            self._reconnect.set()
        self.status.set(message, level, values)
        self.status.publish()

    def destroy_node(self):
        if self._destroyed:
            return False
        self._destroyed = True
        self._stop.set()
        for timer in (self._publish_timer, self._state_timer, self._status_timer):
            timer.cancel()
        for worker in (self._poll_thread, self._capture_thread):
            if worker is not None and worker.is_alive():
                worker.join(timeout=4.0)
        return super().destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    node = executor = None
    rclpy.init(args=ros_args)
    try:
        node = Pocket4Node(parsed.config)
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
