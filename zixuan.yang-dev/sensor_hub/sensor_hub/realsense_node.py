"""Bridge RealSense streams into standard ROS topics.

The default backend subscribes to the shared depth publisher used by the G1
control deployment. It does not open the physical camera. An explicit
``source: local`` setting retains the standalone librealsense backend.
"""
from __future__ import annotations

import argparse
import importlib
import json
import math
import os
import sys
import threading
import time
from array import array
from typing import Any, Optional

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, Imu

from .config import get_section
from .depth_stream import StaleDepthCaptureError, decode_depth_packet, validate_depth_capture
from .latest_frame import LatestFrame
from .node_utils import StatusPublisher, declare_config, qos_profile, status_values


def _import_realsense():
    try:
        return importlib.import_module("pyrealsense2")
    except ImportError:
        # The standalone backend uses the deployment's dedicated venv.
        candidates = [
            "/home/unitree/pihai/hiking_deploy_g1/.venv/lib/python3.8/site-packages",
            "/home/unitree/pihai/Hiking_deploy/.venv/lib/python3.8/site-packages",
        ]
        for candidate in candidates:
            if candidate not in sys.path:
                sys.path.insert(0, candidate)
        return importlib.import_module("pyrealsense2")


def _import_zmq():
    try:
        return importlib.import_module("zmq")
    except ImportError:
        # pihai's camera publisher runs in this Python 3.8 virtualenv. Foxy
        # nodes use /usr/bin/python3, so make its pyzmq package visible here.
        candidates = [
            "/home/unitree/pihai/hiking_deploy_g1/.venv/lib/python3.8/site-packages",
        ]
        for candidate in candidates:
            if os.path.isdir(candidate) and candidate not in sys.path:
                sys.path.insert(0, candidate)
        return importlib.import_module("zmq")


def decode_shared_auxiliary(parts, kind):
    """Decode additive RGB/IMU channels; capture time stays Unix nanoseconds.

    RGB retains the existing two-part v1 header/payload. IMU v1 is one JSON
    object per accel or gyro sample, in m/s^2 or rad/s respectively.
    """
    if len(parts) != (2 if kind == "color" else 1):
        raise ValueError("wrong shared %s packet part count" % kind)
    header = json.loads(parts[0].decode("utf-8"))
    if (not isinstance(header, dict) or isinstance(header.get("version"), bool) or
            header.get("version") != 1 or header.get("clock") != "unix_time"):
        raise ValueError("shared auxiliary packet requires v1 unix_time metadata")
    for key in ("frame_id", "capture_time_ns"):
        if isinstance(header.get(key), bool) or not isinstance(header.get(key), int):
            raise ValueError("shared auxiliary %s must be an integer" % key)
    if header["frame_id"] < 0 or not 0 < header["capture_time_ns"] < 2_147_483_648_000_000_000:
        raise ValueError("shared auxiliary capture identity is out of range")
    if kind == "color":
        width, height = header.get("width"), header.get("height")
        if (isinstance(width, bool) or isinstance(height, bool) or
                not isinstance(width, int) or not isinstance(height, int) or width <= 0 or height <= 0 or
                header.get("dtype") != "uint8" or header.get("encoding") != "rgb8" or header.get("channels") != 3):
            raise ValueError("shared RGB metadata is invalid")
        if len(parts[1]) != width * height * 3:
            raise ValueError("shared RGB payload size differs from dimensions")
        if any(k in header for k in ("fx", "fy", "ppx", "ppy")):
            intrinsics = [float(header[k]) for k in ("fx", "fy", "ppx", "ppy")]
            if not all(math.isfinite(v) for v in intrinsics) or min(intrinsics[:2]) <= 0:
                raise ValueError("shared RGB intrinsics are invalid")
        return header, np.frombuffer(parts[1], dtype=np.uint8).reshape(height, width, 3)
    stream = header.get("stream")
    if stream not in ("accel", "gyro") or header.get("unit") != ("m/s^2" if stream == "accel" else "rad/s"):
        raise ValueError("shared IMU stream or units are invalid")
    value = header.get("value")
    if not isinstance(value, list) or len(value) != 3 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in value):
        raise ValueError("shared IMU vector must contain three finite values")
    return header, tuple(float(v) for v in value)


class RealSenseNode(Node):
    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("realsense_sensor_node")
        config = declare_config(self, config_path)
        self.settings = get_section(config, "realsense")
        self.source = str(self.settings.get("source", "pihai_zmq"))
        self.shared_endpoint = str(self.settings.get("shared_endpoint", "tcp://127.0.0.1:5557"))
        self.shared_color_endpoint = str(self.settings.get("shared_color_endpoint", "tcp://127.0.0.1:5558"))
        self.shared_imu_endpoint = str(self.settings.get("shared_imu_endpoint", "tcp://127.0.0.1:5560"))
        self._auxiliary_state = {}
        self._auxiliary_threads = []
        self.shared_rcv_hwm = max(1, int(self.settings.get("shared_rcv_hwm", 2)))
        self.shared_stale_after = float(self.settings.get("shared_stale_after_sec", 2.0))
        self.shared_max_capture_age = float(self.settings.get("shared_max_capture_age_sec", 2.0))
        self.shared_future_tolerance = float(self.settings.get("shared_future_tolerance_sec", 0.25))
        for name, value in (("shared_stale_after_sec", self.shared_stale_after),
                            ("shared_max_capture_age_sec", self.shared_max_capture_age)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + " must be finite and positive")
        if not math.isfinite(self.shared_future_tolerance) or self.shared_future_tolerance < 0:
            raise ValueError("shared_future_tolerance_sec must be finite and nonnegative")
        self.depth_width = int(self.settings.get("depth_width", 640))
        self.depth_height = int(self.settings.get("depth_height", 480))
        self.depth_fps = int(self.settings.get("depth_fps", 60))
        self.color_width = int(self.settings.get("color_width", 640))
        self.color_height = int(self.settings.get("color_height", 480))
        self.color_fps = int(self.settings.get("color_fps", 30))
        self.serial = str(self.settings.get("serial", "")) or None
        self.reconnect_seconds = float(self.settings.get("reconnect_seconds", 5.0))
        self.allow_partial_streams = bool(self.settings.get("allow_partial_streams", True))
        self.depth_frame_id = str(self.settings.get("frame_id", "realsense_depth_optical_frame"))
        self.color_frame_id = str(self.settings.get("color_frame_id", "realsense_color_optical_frame"))
        qoses = get_section(config, "qos")
        self.depth_pub = self.create_publisher(Image, "/sensors/depth/image_raw", qos_profile(qoses.get("image", {"depth": 2})))
        self.color_pub = self.create_publisher(Image, "/sensors/realsense/color/image_raw", qos_profile(qoses.get("image", {"depth": 2})))
        self.depth_info_pub = self.create_publisher(CameraInfo, "/sensors/depth/camera_info", 10)
        self.color_info_pub = self.create_publisher(CameraInfo, "/sensors/realsense/color/camera_info", 10)
        self.imu_pub = self.create_publisher(Imu, "/sensors/realsense/imu", qos_profile(qoses.get("imu", {"depth": 20})))
        self.status = StatusPublisher(self, "sensor_hub/realsense", "/sensors/realsense/status", "realsense")
        self._stop = threading.Event()
        self._pipeline = None
        self._color_enabled = False
        self._imu_acceleration = None
        self._imu_angular_velocity = None
        self._shared_lock = threading.Lock()
        self._shared_pending = LatestFrame()
        self._shared_reconnect = threading.Event()
        self._shared_state = {
            "received_count": 0,
            "invalid_packet_count": 0,
            "stale_reconnect_count": 0,
            "suppressed_warning_count": 0,
            "last_warning_monotonic": None,
            "last_frame_id": None,
            "last_capture_time_ns": None,
            "last_receive_monotonic": None,
            "last_receive_hz": 0.0,
            "depth_scale_m": None,
            "width": None,
            "height": None,
            "last_error": "",
        }
        self._thread = threading.Thread(target=self._capture_loop, name="realsense-capture", daemon=True)
        self._status_timer = self.create_timer(1.0, self._publish_status)
        self._thread.start()

    def _start_pipeline(self):
        rs = _import_realsense()
        stream_sets = [True, False] if self.allow_partial_streams else [True]
        last_error = None
        for include_color in stream_sets:
            pipeline = rs.pipeline()
            config = rs.config()
            if self.serial:
                config.enable_device(self.serial)
            config.enable_stream(rs.stream.depth, self.depth_width, self.depth_height,
                                 rs.format.z16, self.depth_fps)
            if include_color:
                config.enable_stream(rs.stream.color, self.color_width, self.color_height,
                                     rs.format.rgb8, self.color_fps)
            config.enable_stream(rs.stream.accel)
            config.enable_stream(rs.stream.gyro)
            try:
                profile = pipeline.start(config)
                self._pipeline = pipeline
                self._color_enabled = include_color
                return rs, profile
            except Exception as error:
                last_error = error
                try:
                    pipeline.stop()
                except Exception:
                    pass
        raise RuntimeError(str(last_error) if last_error else "RealSense pipeline could not start")

    def _capture_loop(self) -> None:
        if self.source == "pihai_zmq":
            self._shared_capture_loop()
        elif self.source == "local":
            self._local_capture_loop()
        else:
            self.status.set("unsupported RealSense source: " + self.source, DiagnosticStatus.ERROR)

    def _shared_capture_loop(self) -> None:
        """Drain the socket independently of slow ROS message conversion."""
        publisher = threading.Thread(target=self._shared_publish_loop,
                                     name="realsense-publish", daemon=True)
        publisher.start()
        for kind, endpoint in (("color", self.shared_color_endpoint), ("imu", self.shared_imu_endpoint)):
            if endpoint:
                thread = threading.Thread(target=self._shared_auxiliary_loop, args=(kind, endpoint),
                                          name="realsense-shared-" + kind, daemon=True)
                self._auxiliary_threads.append(thread)
                thread.start()
        try:
            self._shared_receive_loop()
        finally:
            self._shared_pending.close()
            publisher.join(timeout=3.0)
            for thread in self._auxiliary_threads:
                thread.join(timeout=3.0)

    def _shared_publish_loop(self) -> None:
        while not self._stop.is_set():
            frame = self._shared_pending.take()
            if frame is None:
                if self._shared_pending.closed:
                    return
                continue
            try:
                self._publish_shared_depth(*frame)
            except StaleDepthCaptureError as error:
                self._note_shared_packet_error(error, stale=True)
                # Only the receive thread owns/closes the ZMQ socket.
                self._shared_reconnect.set()
            except Exception as error:
                if not self._stop.is_set():
                    self._note_shared_packet_error(error)

    def _shared_receive_loop(self) -> None:
        """Keep at most one complete unpublished frame; never wait for ROS."""
        while not self._stop.is_set():
            context = None
            socket = None
            retry_delay = 0.0
            try:
                zmq = _import_zmq()
                context = zmq.Context()
                socket = context.socket(zmq.SUB)
                socket.setsockopt(zmq.LINGER, 0)
                socket.setsockopt(zmq.RCVHWM, self.shared_rcv_hwm)
                socket.setsockopt(zmq.SUBSCRIBE, b"")
                socket.connect(self.shared_endpoint)
                while not self._stop.is_set():
                    if self._shared_reconnect.is_set():
                        self._shared_reconnect.clear()
                        self._shared_pending.clear()
                        retry_delay = 0.1
                        break
                    if not socket.poll(250, zmq.POLLIN):
                        continue
                    parts = socket.recv_multipart()
                    # If the consumer falls behind, discard queued old frames
                    # and publish the newest complete capture instead.
                    while not self._stop.is_set() and socket.poll(0, zmq.POLLIN):
                        parts = socket.recv_multipart()
                    try:
                        metadata, depth = decode_depth_packet(parts)
                        validate_depth_capture(
                            metadata, now_ns=time.time_ns(),
                            max_age_sec=self.shared_max_capture_age,
                            future_tolerance_sec=self.shared_future_tolerance,
                        )
                        if not self._stop.is_set():
                            self._shared_pending.put((metadata, depth))
                    except StaleDepthCaptureError as error:
                        self._note_shared_packet_error(error, stale=True)
                        # RCVHWM/poll(0) cannot discard sender/TCP backlog.
                        # Replace only our own SUB connection, retaining the
                        # last accepted capture history and all freshness guards.
                        retry_delay = 0.1
                        break
                    except (TypeError, ValueError) as error:
                        self._note_shared_packet_error(error)
                        continue
            except Exception as error:
                if not self._stop.is_set():
                    with self._shared_lock:
                        self._shared_state["last_error"] = str(error)
                    self.get_logger().warning("Shared RealSense depth unavailable: %s" % error)
                    retry_delay = self.reconnect_seconds
            finally:
                if socket is not None:
                    socket.close(0)
                if context is not None:
                    context.term()
            if retry_delay:
                self._stop.wait(retry_delay)

    def _shared_auxiliary_loop(self, kind, endpoint):
        """Independent subscriptions keep image conversion off the depth path."""
        zmq = _import_zmq()
        while not self._stop.is_set():
            context = zmq.Context()
            socket = context.socket(zmq.SUB)
            socket.setsockopt(zmq.LINGER, 0)
            socket.setsockopt(zmq.RCVHWM, self.shared_rcv_hwm)
            socket.setsockopt(zmq.SUBSCRIBE, b"")
            try:
                socket.connect(endpoint)
                while not self._stop.is_set():
                    if not socket.poll(250, zmq.POLLIN):
                        continue
                    # Keep newest complete RGB and newest of each motion stream.
                    pending = {}
                    while True:
                        header, value = decode_shared_auxiliary(socket.recv_multipart(), kind)
                        pending[header.get("stream", kind)] = (header, value)
                        if not socket.poll(0, zmq.POLLIN):
                            break
                    for key, (header, value) in pending.items():
                        previous = self._auxiliary_state.get(key, {})
                        validation = dict(max_age_sec=self.shared_max_capture_age,
                            future_tolerance_sec=self.shared_future_tolerance,
                            last_capture_time_ns=previous.get("capture_time_ns"),
                            last_frame_id=previous.get("frame_id"))
                        validate_depth_capture(header, now_ns=time.time_ns(), **validation)
                        stamp_ns = header["capture_time_ns"]
                        stamp = Time(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)
                        if kind == "color":
                            message = Image()
                            message.header.stamp, message.header.frame_id = stamp, self.color_frame_id
                            message.height, message.width = value.shape[:2]
                            message.encoding, message.is_bigendian = "rgb8", 0
                            message.step, message.data = message.width * 3, array("B", value.tobytes(order="C"))
                            validate_depth_capture(header, now_ns=time.time_ns(), **validation)
                            self.color_pub.publish(message)
                            if all(k in header for k in ("fx", "fy", "ppx", "ppy")):
                                info = CameraInfo()
                                info.header, info.width, info.height = message.header, message.width, message.height
                                fx, fy, ppx, ppy = (float(header[k]) for k in ("fx", "fy", "ppx", "ppy"))
                                info.k = [fx, 0.0, ppx, 0.0, fy, ppy, 0.0, 0.0, 1.0]
                                info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                                info.p = [fx, 0.0, ppx, 0.0, 0.0, fy, ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
                                self.color_info_pub.publish(info)
                        else:
                            message = Imu()
                            message.header.stamp, message.header.frame_id = stamp, "realsense_imu_link"
                            message.orientation_covariance[0] = -1.0
                            vectors = {key: {"value": value, "capture_time_ns": stamp_ns}}
                            other = "gyro" if key == "accel" else "accel"
                            cached = self._auxiliary_state.get(other)
                            if cached and 0 <= stamp_ns - cached["capture_time_ns"] <= self.shared_max_capture_age * 1e9:
                                vectors[other] = cached
                            for stream, attr, covariance in (("accel", "linear_acceleration", "linear_acceleration_covariance"),
                                                              ("gyro", "angular_velocity", "angular_velocity_covariance")):
                                if stream in vectors:
                                    vector = getattr(message, attr)
                                    vector.x, vector.y, vector.z = vectors[stream]["value"]
                                else:
                                    getattr(message, covariance)[0] = -1.0
                            validate_depth_capture(header, now_ns=time.time_ns(), **validation)
                            self.imu_pub.publish(message)
                        self._auxiliary_state[key] = {"capture_time_ns": stamp_ns, "frame_id": header["frame_id"],
                                                      "value": value if kind == "imu" else None,
                                                      "receive_monotonic": time.monotonic()}
            except Exception as error:
                if not self._stop.is_set():
                    self.get_logger().warning("Shared RealSense %s unavailable: %s" % (kind, error))
            finally:
                socket.close(0)
                context.term()
            self._stop.wait(0.1)

    def _note_shared_packet_error(self, error: Exception, stale: bool = False) -> None:
        now = time.monotonic()
        with self._shared_lock:
            state = self._shared_state
            state["invalid_packet_count"] += 1
            state["last_error"] = str(error)
            if stale:
                state["stale_reconnect_count"] += 1
            previous = state["last_warning_monotonic"]
            warn = previous is None or now - previous >= 5.0
            if warn:
                state["last_warning_monotonic"] = now
            else:
                state["suppressed_warning_count"] += 1
        if warn:
            prefix = "Stale shared depth; reconnecting subscriber" if stale else "Invalid shared depth packet"
            self.get_logger().warning("%s: %s" % (prefix, error))

    def _publish_shared_depth(self, metadata: dict, data: np.ndarray) -> None:
        if self._stop.is_set():
            return
        with self._shared_lock:
            state = dict(self._shared_state)
        validation = dict(max_age_sec=self.shared_max_capture_age,
            future_tolerance_sec=self.shared_future_tolerance,
            last_capture_time_ns=state["last_capture_time_ns"], last_frame_id=state["last_frame_id"],
        )
        validate_depth_capture(metadata, now_ns=time.time_ns(), **validation)
        message = Image()
        stamp_ns = int(metadata["capture_time_ns"])
        message.header.stamp = Time(sec=stamp_ns // 1_000_000_000,
                                    nanosec=stamp_ns % 1_000_000_000)
        message.header.frame_id = self.depth_frame_id
        message.height, message.width = data.shape
        message.encoding = "16UC1"
        message.is_bigendian = 0
        message.step = int(message.width * np.dtype(np.uint16).itemsize)
        message.data = array("B", data.tobytes(order="C"))
        # Conversion may take long enough to expire an otherwise fresh packet.
        validate_depth_capture(metadata, now_ns=time.time_ns(), **validation)
        if self._stop.is_set():
            return
        self.depth_pub.publish(message)

        # The shared protocol carries pinhole intrinsics, but not the lens
        # distortion model/coefficients. Publish the known K/P matrices while
        # leaving D and distortion_model unspecified rather than inventing a
        # zero-distortion calibration.
        info = CameraInfo()
        info.header = message.header
        info.width, info.height = message.width, message.height
        fx, fy = float(metadata["fx"]), float(metadata["fy"])
        ppx, ppy = float(metadata["ppx"]), float(metadata["ppy"])
        info.k = [fx, 0.0, ppx, 0.0, fy, ppy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, ppx, 0.0, 0.0, fy, ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.depth_info_pub.publish(info)

        now = time.monotonic()
        with self._shared_lock:
            previous = self._shared_state["last_receive_monotonic"]
            if previous is not None and now > previous:
                instantaneous_hz = 1.0 / (now - previous)
                previous_hz = self._shared_state["last_receive_hz"]
                self._shared_state["last_receive_hz"] = (
                    instantaneous_hz if previous_hz <= 0.0
                    else 0.2 * instantaneous_hz + 0.8 * previous_hz
                )
            self._shared_state.update({
                "received_count": self._shared_state["received_count"] + 1,
                "last_frame_id": int(metadata["frame_id"]),
                "last_capture_time_ns": stamp_ns,
                "last_receive_monotonic": now,
                "depth_scale_m": float(metadata["depth_scale"]),
                "width": int(metadata["width"]),
                "height": int(metadata["height"]),
                "last_error": "",
            })

    def _local_capture_loop(self) -> None:
        while not self._stop.is_set():
            pipeline = None
            try:
                rs, profile = self._start_pipeline()
                depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
                depth_intrinsics = profile.get_stream(rs.stream.depth).as_video_stream_profile().get_intrinsics()
                color_intrinsics = None
                if self._color_enabled:
                    color_intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
                self.status.set("receiving" if self._color_enabled else "receiving depth/IMU; color unavailable",
                                DiagnosticStatus.OK if self._color_enabled else DiagnosticStatus.WARN,
                                values=status_values(depth_scale_m=depth_scale,
                                                                   depth_resolution="{}x{}".format(self.depth_width, self.depth_height),
                                                                   color_resolution="{}x{}".format(self.color_width, self.color_height),
                                                                   color_enabled=self._color_enabled,
                                                                   depth_timestamp_unit="16UC1 device units; multiply by depth_scale_m",
                                                                   depth_intrinsics="available", color_intrinsics="available"))
                pipeline = self._pipeline
                while not self._stop.is_set():
                    frames = pipeline.wait_for_frames(1000)
                    depth = frames.get_depth_frame()
                    color = frames.get_color_frame() if self._color_enabled else None
                    if depth:
                        array = np.asanyarray(depth.get_data()).copy()
                        self._publish_depth(array, depth_scale, depth.get_timestamp(), depth_intrinsics)
                    if color:
                        array = np.asanyarray(color.get_data()).copy()
                        self._publish_color(array, color.get_timestamp(), color_intrinsics)
                    for frame in frames:
                        try:
                            stream = frame.get_profile().stream_type()
                        except Exception:
                            continue
                        if stream in (rs.stream.accel, rs.stream.gyro):
                            self._publish_motion(frame, stream, rs)
            except Exception as error:
                if not self._stop.is_set():
                    self.status.set("unavailable: " + str(error), DiagnosticStatus.ERROR)
                    self.get_logger().warning("RealSense unavailable: %s" % error)
                    self._stop.wait(self.reconnect_seconds)
            finally:
                current = self._pipeline
                self._pipeline = None
                if current is not None:
                    try:
                        current.stop()
                    except Exception:
                        pass

    def _stamp_from_ms(self, milliseconds: float):
        """Return a ROS-time stamp for a device frame.

        RealSense timestamps are device-relative milliseconds, not Unix/ROS
        time.  The normalized topic therefore uses host receive time in its
        header; the raw device timestamp remains available in the device log
        and diagnostics instead of being mistaken for an epoch timestamp.
        """
        return self.get_clock().now().to_msg()

    @staticmethod
    def _camera_info(message: Image, intrinsics: Any, rs: Any) -> CameraInfo:
        info = CameraInfo()
        info.header = message.header
        info.width, info.height = message.width, message.height
        info.distortion_model = "equidistant" if intrinsics.model == rs.distortion.kannala_brandt4 else "plumb_bob"
        info.d = [float(value) for value in intrinsics.coeffs]
        info.k = [float(intrinsics.fx), 0.0, float(intrinsics.ppx),
                  0.0, float(intrinsics.fy), float(intrinsics.ppy),
                  0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [float(intrinsics.fx), 0.0, float(intrinsics.ppx), 0.0,
                  0.0, float(intrinsics.fy), float(intrinsics.ppy), 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    def _publish_depth(self, data: np.ndarray, scale: float, milliseconds: float, intrinsics: Any) -> None:
        contiguous = np.ascontiguousarray(data, dtype=np.uint16)
        message = Image()
        message.header.stamp = self._stamp_from_ms(milliseconds)
        message.header.frame_id = self.depth_frame_id
        message.height, message.width = contiguous.shape[:2]
        message.encoding = "16UC1"
        message.is_bigendian = 0
        message.step = int(contiguous.strides[0])
        message.data = array("B", contiguous.tobytes())
        self.depth_pub.publish(message)
        if intrinsics is not None:
            self.depth_info_pub.publish(self._camera_info(message, intrinsics, _import_realsense()))

    def _publish_color(self, data: np.ndarray, milliseconds: float, intrinsics: Any) -> None:
        contiguous = np.ascontiguousarray(data, dtype=np.uint8)
        message = Image()
        message.header.stamp = self._stamp_from_ms(milliseconds)
        message.header.frame_id = self.color_frame_id
        message.height, message.width = contiguous.shape[:2]
        message.encoding = "rgb8"
        message.is_bigendian = 0
        message.step = int(contiguous.strides[0])
        message.data = array("B", contiguous.tobytes())
        self.color_pub.publish(message)
        if intrinsics is not None:
            self.color_info_pub.publish(self._camera_info(message, intrinsics, _import_realsense()))

    def _publish_motion(self, frame: Any, stream: Any, rs: Any) -> None:
        motion = frame.as_motion_frame().get_motion_data()
        value = (float(motion.x), float(motion.y), float(motion.z))
        if stream == rs.stream.accel:
            self._imu_acceleration = value
        else:
            self._imu_angular_velocity = value
        imu = Imu()
        imu.header.stamp = self._stamp_from_ms(frame.get_timestamp())
        imu.header.frame_id = "realsense_imu_link"
        imu.orientation_covariance[0] = -1.0
        if self._imu_acceleration is not None:
            imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = self._imu_acceleration
            imu.linear_acceleration_covariance[0] = 0.0
        else:
            imu.linear_acceleration_covariance[0] = -1.0
        if self._imu_angular_velocity is not None:
            imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = self._imu_angular_velocity
            imu.angular_velocity_covariance[0] = 0.0
        else:
            imu.angular_velocity_covariance[0] = -1.0
        self.imu_pub.publish(imu)

    def _auxiliary_fresh(self, key):
        state = self._auxiliary_state.get(key)
        if not state:
            return False
        age = (time.time_ns() - state["capture_time_ns"]) / 1e9
        return (0 <= time.monotonic() - state["receive_monotonic"] <= self.shared_stale_after and
                -self.shared_future_tolerance <= age <= self.shared_max_capture_age)

    def _publish_status(self) -> None:
        if self.source == "pihai_zmq":
            with self._shared_lock:
                state = dict(self._shared_state)
            last_receive = state["last_receive_monotonic"]
            age = None if last_receive is None else max(0.0, time.monotonic() - last_receive)
            capture_ns = state["last_capture_time_ns"]
            capture_age = None if capture_ns is None else (time.time_ns() - capture_ns) / 1_000_000_000
            values = status_values(
                source="pihai_zmq",
                source_endpoint=self.shared_endpoint,
                received_count=state["received_count"],
                invalid_packet_count=state["invalid_packet_count"],
                stale_reconnect_count=state["stale_reconnect_count"],
                suppressed_warning_count=state["suppressed_warning_count"],
                pending_replaced_count=self._shared_pending.replaced_count,
                last_frame_id=state["last_frame_id"],
                capture_time_ns=state["last_capture_time_ns"],
                latest_age_seconds=age,
                capture_age_seconds=capture_age,
                input_hz=round(state["last_receive_hz"], 2),
                width=state["width"],
                height=state["height"],
                depth_scale_m=state["depth_scale_m"],
                color_available=self._auxiliary_fresh("color"),
                imu_available=self._auxiliary_fresh("accel") and self._auxiliary_fresh("gyro"),
                distortion_coefficients_available=False,
                last_error=state["last_error"],
            )
            if state["last_error"]:
                self.status.set("shared depth error: " + state["last_error"], DiagnosticStatus.ERROR, values)
            elif age is None:
                self.status.set("waiting for pihai shared depth stream", DiagnosticStatus.WARN, values)
            elif (age > self.shared_stale_after or capture_age > self.shared_max_capture_age or
                  capture_age < -self.shared_future_tolerance):
                self.status.set("pihai shared depth stream is stale", DiagnosticStatus.ERROR, values)
            else:
                self.status.set("receiving from the single shared RealSense capture",
                                DiagnosticStatus.OK, values)
        self.status.publish()

    def destroy_node(self):
        self._stop.set()
        self._shared_pending.close()
        pipeline = self._pipeline
        if pipeline is not None:
            try:
                pipeline.stop()
            except Exception:
                pass
        if self._thread.is_alive():
            self._thread.join(timeout=3.0)
        return super().destroy_node()


def main(args=None) -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = RealSenseNode(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
