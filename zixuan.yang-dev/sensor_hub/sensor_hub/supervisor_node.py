"""Monitor required streams and apply each driver's collection timeout policy."""
from __future__ import annotations

import argparse
import json
import math
import time
from typing import Dict, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from .config import active_streams, get_section
from .node_utils import StatusPublisher, declare_config


class SupervisorNode(Node):
    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("sensor_hub_supervisor")
        self.config = declare_config(self, config_path)
        settings = get_section(self.config, "supervisor")
        self.startup_timeout = float(settings.get("startup_timeout_sec", 60.0))
        self.stale_after = float(settings.get("stale_after_sec", 2.0))
        self.recovery_timeout = float(settings.get("recovery_timeout_sec", 8.0))
        if not math.isfinite(self.recovery_timeout) or self.recovery_timeout <= 0:
            raise ValueError("supervisor.recovery_timeout_sec must be finite and positive")
        self.started = time.monotonic()
        self.streams = active_streams(self.config)
        self._direct_streams = {name for name, spec in self.streams.items()
                                if get_section(spec, "buffer").get("enabled", True) is False}
        unsupported = {name for name in self._direct_streams if self.streams[name].get("required", False)} - {"phone_image", "phone_image_hd", "pocket3_image", "pocket3_image_hd", "pocket3_image_low"}
        if unsupported:
            raise ValueError("No direct health monitor for required streams: " + ",".join(sorted(unsupported)))
        self.drivers = get_section(self.config, "drivers")
        self._stream_states: Dict[str, dict] = {}
        self._failed = False
        self._collection_active = True
        self._ready = False
        self._fresh_after_ns = 0
        self._unhealthy_since: Dict[str, float] = {}
        self.status = StatusPublisher(self, "sensor_hub/system", "/sensors/system/status", "sensor_hub")
        self._sub = self.create_subscription(DiagnosticArray, "/sensors/buffer/status", self._callback, 10)
        self._phone_sub = self.create_subscription(
            DiagnosticArray, "/sensors/phone/status", self._on_phone_status, 10
        ) if {"phone_image", "phone_image_hd"}.intersection(self._direct_streams) else None
        self._pocket3_sub = self.create_subscription(
            DiagnosticArray, "/sensors/pocket3/status", self._on_pocket3_status, 10
        ) if {"pocket3_image", "pocket3_image_hd", "pocket3_image_low"}.intersection(self._direct_streams) else None
        active_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._active_sub = self.create_subscription(
            Bool, "/sensors/system/active", self._on_active, active_qos
        )
        self._timer = self.create_timer(0.5, self._check)

    def _on_active(self, message: Bool) -> None:
        active = bool(message.data)
        if not active:
            self._unhealthy_since.clear()
        if active and not self._collection_active:
            self.started = time.monotonic()
            self._fresh_after_ns = time.time_ns()
            self._stream_states.clear()
            self._ready = False
            self._failed = False
            self._unhealthy_since.clear()
        self._collection_active = active

    def _callback(self, message: DiagnosticArray) -> None:
        for status in message.status:
            prefix = "sensor_hub/buffer/"
            if not status.name.startswith(prefix):
                continue
            name = status.name[len(prefix):]
            if name in self._direct_streams:
                continue  # An intentionally empty image buffer is not a failed camera.
            values = {}
            for item in status.values:
                try:
                    values[item.key] = json.loads(item.value)
                except (TypeError, ValueError):
                    values[item.key] = item.value
            age = values.get("latest_age_seconds")
            try:
                age = float(age) if age is not None else math.inf
            except (TypeError, ValueError):
                age = math.inf
            if not math.isfinite(age) or age < 0:
                age = math.inf
            try:
                size = max(0, int(values.get("size", 0) or 0))
                receive_ns = int(values.get("latest_receive_timestamp_ns", 0) or 0)
            except (TypeError, ValueError, OverflowError):
                size, receive_ns = 0, 0
            # BufferManager runs on this host. Account for diagnostic transport
            # delay as well as later silence, rather than trusting a queued
            # report's old, small age indefinitely.
            if receive_ns > 0:
                receive_age = (time.time_ns() - receive_ns) / 1e9
                if receive_age >= 0.0:
                    age = max(age, receive_age)
            self._stream_states[name] = {
                "level": status.level,
                "message": status.message,
                "size": size,
                "age": age,
                "diagnostic_received_monotonic": time.monotonic(),
                "receive_timestamp_ns": receive_ns,
                "valid": values.get("latest_valid", True),
            }

    def _on_phone_status(self, message: DiagnosticArray) -> None:
        SupervisorNode._on_camera_status(self, message, "sensor_hub/phone_camera",
                                         (("phone_image", ""), ("phone_image_hd", "hd_")))

    def _on_pocket3_status(self, message: DiagnosticArray) -> None:
        SupervisorNode._on_camera_status(self, message, "sensor_hub/pocket3",
                                         (("pocket3_image", ""), ("pocket3_image_hd", "hd_"), ("pocket3_image_low", "low_")))

    def _on_camera_status(self, message: DiagnosticArray, diagnostic_name, streams) -> None:
        if not {name for name, _ in streams}.intersection(self._direct_streams):
            return
        for status in message.status:
            if status.name != diagnostic_name:
                continue
            values = {}
            for item in status.values:
                try:
                    values[item.key] = json.loads(item.value)
                except (TypeError, ValueError):
                    values[item.key] = item.value
            for name, prefix in streams:
                if name not in self._direct_streams:
                    continue
                try:
                    count = max(0, int(values.get(prefix + "published_count", 0)))
                    published_ns = max(0, int(values.get(prefix + "last_publish_timestamp_ns") or 0))
                    age = float(values.get(prefix + "latest_age_seconds"))
                    if not math.isfinite(age) or age < 0:
                        age = math.inf
                except (TypeError, ValueError, OverflowError):
                    count, published_ns, age = 0, 0, math.inf
                if published_ns:
                    age = max(age, max(0.0, (time.time_ns() - published_ns) / 1e9))
                valid = count > 0 and published_ns > 0 and values.get("phase") == "receiving"
                self._stream_states[name] = {
                    "level": status.level, "message": status.message,
                    "size": 1 if count and published_ns else 0, "age": age,
                    "diagnostic_received_monotonic": time.monotonic(),
                    "receive_timestamp_ns": published_ns, "valid": valid,
                }

    def _check(self) -> None:
        if not self._collection_active:
            self._unhealthy_since.clear()
            self.status.set("collection paused", DiagnosticStatus.WARN, {"active": False})
            self.status.publish()
            return
        now = time.monotonic()
        required = []
        recoverable = set()
        for name, spec in self.streams.items():
            if (not isinstance(spec, dict) or spec.get("enabled", True) is False
                    or not bool(spec.get("required", False))):
                continue
            driver = spec.get("driver")
            driver_config = self.drivers.get(driver, {}) if driver else {}
            if isinstance(driver_config, dict):
                if (driver_config.get("enabled", True) is False
                        or driver_config.get("required", True) is False):
                    continue
                if driver_config.get("fail_on_stream_timeout", True) is False:
                    recoverable.add(name)
            required.append(name)
        missing = [name for name in required if name not in self._stream_states
                   or self._stream_states[name]["size"] <= 0
                   or self._stream_states[name]["receive_timestamp_ns"] < self._fresh_after_ns]
        stale = [name for name in required if name in self._stream_states
                 and (self._stream_states[name]["age"]
                      + max(0.0, now - self._stream_states[name]["diagnostic_received_monotonic"]))
                 > float(self.streams[name].get("stale_after_sec", self.stale_after))]
        invalid = [name for name in required if name in self._stream_states
                   and self._stream_states[name].get("valid") is False]
        healthy = not missing and not stale and not invalid
        unhealthy = set(missing + stale + invalid)
        blocking = unhealthy - recoverable
        elapsed = now - self.started
        runtime = self._ready
        expired_startup = []
        expired_runtime = []
        if runtime:
            for name in tuple(self._unhealthy_since):
                if name not in blocking:
                    self._unhealthy_since.pop(name, None)
            for name in required:
                if name in blocking:
                    since = self._unhealthy_since.setdefault(name, now)
                    if now - since >= self.recovery_timeout:
                        expired_runtime.append(name)
        else:
            self._unhealthy_since.clear()
            for name in required:
                if name not in blocking:
                    continue
                stream = self.streams.get(name, {})
                driver = stream.get("driver") if isinstance(stream, dict) else None
                driver_config = self.drivers.get(driver, {}) if driver else {}
                timeout = float(driver_config.get("startup_timeout_sec", self.startup_timeout)) \
                    if isinstance(driver_config, dict) else self.startup_timeout
                if elapsed >= timeout:
                    expired_startup.append(name)
        expired = expired_runtime or expired_startup
        if blocking:
            phase = "recovery" if runtime else "startup"
        else:
            # Once strict streams are ready, enforce their runtime recovery deadlines
            # even when a disconnected camera has never published its first frame.
            self._ready = True
            phase = "running" if healthy else "degraded"
        values = {"active": True, "required_streams": ",".join(required), "missing_streams": ",".join(missing),
                  "stale_streams": ",".join(stale), "invalid_streams": ",".join(invalid),
                  "degraded_streams": ",".join(name for name in required if name in recoverable and name in unhealthy),
                  "phase": phase,
                  "startup_elapsed_seconds": round(elapsed, 2) if phase == "startup" else None,
                  "expired_startup_streams": ",".join(expired_startup),
                  "expired_runtime_streams": ",".join(expired_runtime),
                  "recovery_timeout_seconds": self.recovery_timeout,
                  "runtime_unhealthy_seconds": {
                      name: round(now - since, 2) for name, since in self._unhealthy_since.items()
                  }}
        if healthy:
            self.status.set("all required streams healthy", DiagnosticStatus.OK, values)
        elif phase == "degraded":
            self.status.set("collection degraded; waiting for stream recovery", DiagnosticStatus.WARN, values)
        elif runtime:
            self.status.set(
                "required streams failed runtime recovery" if expired_runtime
                else "required streams unhealthy; waiting for recovery",
                DiagnosticStatus.ERROR if expired_runtime else DiagnosticStatus.WARN, values,
            )
        else:
            self.status.set("waiting for required streams", DiagnosticStatus.WARN, values)
        self.status.publish()
        if expired and not self._failed:
            self._failed = True
            message = "Required sensor streams failed runtime recovery" if expired_runtime \
                else "Required sensor streams failed startup readiness"
            self.get_logger().fatal("%s: %s" % (message, values))
            # Raising SystemExit from the ROS executor produces a non-zero child
            # exit; launch.py watches this required process and shuts down peers.
            raise SystemExit(2)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = SupervisorNode(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
