"""Publish the existing scrcpy camera stream as a ROS Image topic."""
from __future__ import annotations

import argparse
from array import array
import json
import os
import sys
import threading
import time
from typing import Optional

import numpy as np
import cv2
import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from builtin_interfaces.msg import Time
from std_msgs.msg import String

from .config import active_streams, get_section, repo_root
from .node_utils import StatusPublisher, declare_config, qos_profile, status_values


class PhoneCameraNode(Node):
    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("phone_camera_node")
        config = declare_config(self, config_path)
        self.settings = get_section(config, "phone_camera")
        self.width = int(self.settings.get("width", 640))
        self.height = int(self.settings.get("height", 360))
        streams = active_streams(config)
        self.standard_enabled = "phone_image" in streams or "streams" not in config
        self.hd_enabled = "phone_image_hd" in streams
        self.hd_width = int(self.settings.get("hd_width", 1280))
        self.hd_height = int(self.settings.get("hd_height", 720))
        self.reader_width = self.hd_width if self.hd_enabled else self.width
        self.reader_height = self.hd_height if self.hd_enabled else self.height
        cv2.setNumThreads(1)  # Keep phone image resizing on one worker.
        self.capture_width = int(self.settings.get("capture_width", self.width))
        self.capture_height = int(self.settings.get("capture_height", self.height))
        self.fps = int(self.settings.get("fps", 30))
        self.read_fps = self.settings.get("read_fps")
        self.facing = str(self.settings.get("facing", "back"))
        self.camera_id = str(self.settings.get("camera_id", "")) or None
        self.serial = str(self.settings.get("serial", "")) or None
        self.frame_id = str(self.settings.get("frame_id", "phone_camera_optical_frame"))
        self.reconnect_seconds = float(self.settings.get("reconnect_seconds", 5.0))
        self.startup_timeout = float(self.settings.get("startup_timeout_sec", 15.0))
        self.frame_timeout = float(self.settings.get("frame_timeout_sec", 5.0))
        qos = get_section(config, "qos")
        image_stream = get_section(get_section(config, "streams"), "phone_image")
        image_qos = get_section(image_stream, "qos") or qos.get("image", {"depth": 2})
        self.image_pub = self.create_publisher(Image, "/sensors/phone/image_raw", qos_profile(image_qos)) if self.standard_enabled else None
        self.info_pub = self.create_publisher(CameraInfo, "/sensors/phone/camera_info", 10) if self.standard_enabled else None
        hd_stream = get_section(get_section(config, "streams"), "phone_image_hd")
        hd_qos = get_section(hd_stream, "qos") or image_qos
        self.hd_image_pub = self.create_publisher(Image, "/sensors/phone/image_hd_raw", qos_profile(hd_qos)) if self.hd_enabled else None
        self.hd_info_pub = self.create_publisher(CameraInfo, "/sensors/phone/camera_info_hd", 10) if self.hd_enabled else None
        self.status = StatusPublisher(self, "sensor_hub/phone_camera", "/sensors/phone/status", "phone")
        self.timing_pub = self.create_publisher(String, "/sensors/phone/frame_timing", 10)
        self._frame_timing = None
        self._previous_capture_ns = 0
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._capture_loop, name="phone-camera-capture", daemon=True)
        self._camera = None
        self._camera_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._last_publish = None
        self._last_publish_timestamp_ns = None
        self._hd_last_publish = None
        self._hd_last_publish_timestamp_ns = None
        self._hd_published_count = 0
        self._capture_started = None
        self._capture_phase = "starting"
        self._capture_error = ""
        self._published_count = 0
        self._status_timer = self.create_timer(1.0, self._publish_status)
        self._thread.start()

    def _load_camera_class(self):
        root = repo_root()
        path = str(root)
        if path not in sys.path:
            sys.path.insert(0, path)
        from phone_camera.examples.read_camera import ScrcpyCamera
        return ScrcpyCamera

    def _capture_loop(self) -> None:
        while not self._stop.is_set():
            camera = None
            try:
                with self._state_lock:
                    self._capture_phase = "starting"
                    self._capture_error = ""
                    self._capture_started = time.monotonic()
                    self._last_publish = None
                    self._last_publish_timestamp_ns = None
                    self._hd_last_publish = None
                    self._hd_last_publish_timestamp_ns = None
                camera_class = self._load_camera_class()
                camera = camera_class(
                    serial=self.serial,
                    facing=self.facing,
                    camera_id=self.camera_id,
                    width=self.reader_width,
                    height=self.reader_height,
                    capture_width=self.capture_width,
                    capture_height=self.capture_height,
                    fps=self.fps,
                    read_fps=self.read_fps,
                    startup_timeout_sec=self.startup_timeout,
                    frame_timeout_sec=self.frame_timeout,
                    stop_event=self._stop,
                )
                with self._camera_lock:
                    self._camera = camera
                if self._stop.is_set():
                    break
                camera.start()
                with self._state_lock:
                    self._capture_phase = "waiting"
                    self._capture_started = time.monotonic()
                for frame in camera.frames():
                    if self._stop.is_set():
                        break
                    self._frame_timing = getattr(camera, "last_frame_timing", None)
                    self._publish_frame(frame)
                if not self._stop.is_set():
                    raise RuntimeError("scrcpy camera stream ended")
            except Exception as error:
                if not self._stop.is_set():
                    with self._state_lock:
                        self._capture_phase = "reconnecting"
                        self._capture_error = str(error)
                    self.get_logger().warning("Phone camera unavailable: %s" % error)
            finally:
                with self._camera_lock:
                    if self._camera is camera:
                        self._camera = None
                if camera is not None:
                    try:
                        camera.close()
                    except Exception:
                        pass
            # Release the failed capture before the reconnect backoff.
            self._stop.wait(self.reconnect_seconds)

    def _publish_frame(self, frame: np.ndarray) -> None:
        hd_enabled = getattr(self, "hd_enabled", False)
        reader_width = self.hd_width if hd_enabled else self.width
        reader_height = self.hd_height if hd_enabled else self.height
        if frame is None or getattr(frame, "shape", None) != (reader_height, reader_width, 3):
            raise ValueError("phone camera frame has an unexpected shape")
        timing = dict(getattr(self, "_frame_timing", None) or {"state":"capture_time_unavailable"})
        capture_ns = timing.get("capture_unix_ns")
        stamp = Time()
        if capture_ns:
            wall_now = time.time_ns()
            ros_now = self.get_clock().now().to_msg()
            ros_ns = ros_now.sec * 1000000000 + ros_now.nanosec
            if abs(ros_ns-wall_now)>100000000:
                timing["state"]="ros_clock_not_system_time"
            elif capture_ns<=getattr(self,"_previous_capture_ns",0):
                timing["state"]="nonmonotonic_mapped_capture"
            else:
                # ROS system time and the Unix clock share this epoch on G1.
                stamp.sec,stamp.nanosec=divmod(capture_ns,1000000000)
                self._previous_capture_ns=capture_ns
        timing["header_stamp_ns"]=stamp.sec*1000000000+stamp.nanosec
        timing_pub=getattr(self,"timing_pub",None)
        if timing_pub is not None:
            timing_pub.publish(String(data=json.dumps(timing,separators=(",",":"))))
        if getattr(self, "standard_enabled", True):
            ordinary = frame
            if (reader_width, reader_height) != (self.width, self.height):
                ordinary = cv2.resize(frame, (self.width, self.height), interpolation=cv2.INTER_AREA)
            PhoneCameraNode._publish_image(self, ordinary, stamp, self.image_pub, self.info_pub)
            with self._state_lock:
                self._last_publish = time.monotonic()
                self._last_publish_timestamp_ns = time.time_ns()
                self._published_count += 1
        if hd_enabled:
            PhoneCameraNode._publish_image(self, frame, stamp, self.hd_image_pub, self.hd_info_pub)
            with self._state_lock:
                self._hd_last_publish = time.monotonic()
                self._hd_last_publish_timestamp_ns = time.time_ns()
                self._hd_published_count += 1
        with self._state_lock:
            self._capture_phase = "receiving"
            self._capture_error = ""
            self._last_timing = timing

    def _publish_image(self, frame, stamp, publisher, info_publisher) -> None:
        height, width = frame.shape[:2]
        message = Image()
        message.header.stamp = stamp
        message.header.frame_id = self.frame_id
        message.height = height
        message.width = width
        message.encoding = "bgr8"
        message.is_bigendian = 0
        message.step = width * 3
        # Foxy's bytes setter walks every pixel in Python. array('B') uses
        # the native fast path while owning an independent copy of the frame.
        message.data = array("B", np.ascontiguousarray(frame, dtype=np.uint8).tobytes())
        publisher.publish(message)
        info = CameraInfo()
        info.header = message.header
        info.width = width
        info.height = height
        info.distortion_model = "plumb_bob"
        info_publisher.publish(info)

    def _publish_status(self) -> None:
        now = time.monotonic()
        with self._state_lock:
            phase, error = self._capture_phase, self._capture_error
            started, published = self._capture_started, self._last_publish
            count = self._published_count
            published_ns = self._last_publish_timestamp_ns
            hd_published = getattr(self, "_hd_last_publish", None)
            hd_published_ns = getattr(self, "_hd_last_publish_timestamp_ns", None)
            hd_count = getattr(self, "_hd_published_count", 0)
            timing = getattr(self, "_last_timing", {})
        age = None if published is None else max(0.0, now - published)
        hd_age = None if hd_published is None else max(0.0, now - hd_published)
        values = status_values(width=self.width, height=self.height, configured_fps=self.fps,
                               configured_read_fps=self.read_fps,
                               capture_width=self.capture_width, capture_height=self.capture_height,
                               last_publish_timestamp_ns=published_ns,
                               camera_info_calibrated=False, published_count=count,
                               latest_age_seconds=age, phase=phase, last_error=error,
                               capture_time_state=timing.get("state"),
                               capture_clock_uncertainty_ns=timing.get("uncertainty_ns"))
        values.update(status_values(
            standard_enabled=getattr(self, "standard_enabled", True),
            hd_enabled=getattr(self, "hd_enabled", False),
            hd_width=getattr(self, "hd_width", 1280), hd_height=getattr(self, "hd_height", 720),
            hd_published_count=hd_count, hd_last_publish_timestamp_ns=hd_published_ns,
            hd_latest_age_seconds=hd_age))
        # HD-only mode must use the active channel for overall camera status.
        if not getattr(self, "standard_enabled", True):
            published, age = hd_published, hd_age
        if self._stop.is_set():
            self.status.set("stopped", DiagnosticStatus.WARN, values)
        elif error:
            self.status.set("unavailable: " + error, DiagnosticStatus.ERROR, values)
        elif published is None:
            timed_out = started is not None and now - started > self.startup_timeout
            self.status.set("timed out waiting for first phone camera frame" if timed_out
                            else "waiting for first phone camera frame",
                            DiagnosticStatus.ERROR if timed_out else DiagnosticStatus.WARN, values)
        elif age > self.frame_timeout:
            self.status.set("phone camera stream is stale", DiagnosticStatus.ERROR, values)
        else:
            self.status.set("receiving", DiagnosticStatus.OK, values)
        self.status.publish()

    def destroy_node(self):
        self._stop.set()
        with self._camera_lock:
            camera = self._camera
        if camera is not None:
            try:
                camera.close()
            except Exception:
                pass
        if self._thread.is_alive():
            self._thread.join(timeout=8.0)
        return super().destroy_node()


def main(args=None) -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = PhoneCameraNode(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
