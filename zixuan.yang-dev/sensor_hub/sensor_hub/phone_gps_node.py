"""Poll the existing Android GPS helper and publish NavSatFix."""
from __future__ import annotations

import argparse
import math
import sys
import threading
import time
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

from .config import get_section, repo_root
from .node_utils import StatusPublisher, declare_config, qos_profile, status_values


def _optional_finite_float(value):
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


class PhoneGpsNode(Node):
    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("phone_gps_node")
        config = declare_config(self, config_path)
        self.settings = get_section(config, "phone_gps")
        self.serial = str(self.settings.get("serial", "")) or None
        # This publisher is GPS-only, including when an old config says auto.
        self.source = "gps"
        self.max_age_seconds = float(self.settings.get("max_age_seconds", 5.0))
        if not math.isfinite(self.max_age_seconds) or self.max_age_seconds <= 0:
            raise ValueError("phone_gps.max_age_seconds must be finite and positive")
        self.timeout = int(self.settings.get("timeout_seconds", 60))
        self.accuracy = float(self.settings.get("accuracy_m", 10.0))
        self.poll_seconds = max(0.2, float(self.settings.get("poll_seconds", 2.0)))
        self.continuous = bool(self.settings.get("continuous", True))
        self.frame_id = str(self.settings.get("frame_id", "phone_gps"))
        self.retry_initial_seconds = float(self.settings.get("retry_initial_seconds", 5.0))
        self.retry_max_seconds = float(self.settings.get("retry_max_seconds", 60.0))
        # A new helper writes no result until its first fix or Android timeout.
        self.stream_start_grace_seconds = float(self.settings.get("stream_start_grace_seconds", self.timeout + 12.0))
        self.stream_stale_after_sec = float(self.settings.get("stream_stale_after_sec", max(180.0, self.timeout * 3.0)))
        for name in ("retry_initial_seconds", "retry_max_seconds", "stream_start_grace_seconds", "stream_stale_after_sec"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError("phone_gps." + name + " must be finite and positive")
        if self.retry_max_seconds < self.retry_initial_seconds:
            raise ValueError("phone_gps.retry_max_seconds must be >= retry_initial_seconds")
        qos = get_section(config, "qos")
        self.fix_pub = self.create_publisher(NavSatFix, "/sensors/phone/gps/fix", qos_profile(qos.get("gps", {"reliability": "reliable", "depth": 10})))
        self.status = StatusPublisher(self, "sensor_hub/phone_gps", "/sensors/phone/gps/status", "phone")
        self._lock = threading.Lock()
        self._publish_lock = threading.RLock()
        self._fix_expires_monotonic = None
        self._inflight = False
        self._last_result = None
        self._stream_serial = None
        self._stream_request_id = None
        self._stream_started_monotonic = None
        self._stream_last_valid_monotonic = None
        self._next_retry_monotonic = 0.0
        self._retry_delay_seconds = self.retry_initial_seconds
        self._timer = self.create_timer(self.poll_seconds, self._start_poll)
        self._status_timer = self.create_timer(1.0, self._publish_status)
        self._publish_result({"status": "waiting", "message": "waiting for GPS fix"}, self.serial or "")

    def _start_poll(self) -> None:
        with self._lock:
            if self._inflight or (self.continuous and time.monotonic() < self._next_retry_monotonic):
                return
            self._inflight = True
        thread = threading.Thread(target=self._poll, name="phone-gps-poll", daemon=True)
        thread.start()

    def _poll(self) -> None:
        try:
            if self.continuous and time.monotonic() < self._next_retry_monotonic:
                return
            root = repo_root()
            if str(root) not in sys.path:
                sys.path.insert(0, str(root))
            from phone_gps.read_gps import (
                find_serial, read_location, start_location_stream,
                read_location_stream_result,
            )
            serial = self.serial or find_serial(None)
            if self.continuous:
                if self._stream_request_id is None or self._stream_serial != serial:
                    self._stream_request_id = start_location_stream(
                        serial, self.timeout, self.accuracy, self.source
                    )
                    self._stream_serial = serial
                    self._stream_started_monotonic = time.monotonic()
                    self._stream_last_valid_monotonic = None
                result = read_location_stream_result(
                    serial, self._stream_request_id,
                    timeout_seconds=max(5, min(30, int(self.poll_seconds * 2))),
                    provider_mode=self.source,
                )
                now = time.monotonic()
                if self._gps_fix_state(result, self.max_age_seconds, time.time())[0]:
                    self._stream_last_valid_monotonic = now
                    self._retry_delay_seconds = self.retry_initial_seconds
                elif self._stream_needs_restart(result, now):
                    self._schedule_stream_retry(now)
            else:
                result = read_location(
                    serial,
                    fresh=True,
                    timeout_seconds=self.timeout,
                    target_accuracy_m=self.accuracy,
                    provider_mode=self.source,
                )
            self._last_result = result
            self._publish_result(result, serial)
        except Exception as error:
            result = {"status": "unavailable", "message": str(error), "source": "phone_gps"}
            self._last_result = result
            if self.continuous:
                self._schedule_stream_retry(time.monotonic())
            self._publish_result(result, self.serial or "")
        finally:
            with self._lock:
                self._inflight = False

    def _stream_needs_restart(self, result: dict, now: float) -> bool:
        if "updated_elapsed_realtime_ms" in result:
            # NavigationActivity publishes a heartbeat even while GPS has no
            # fix. Only a stopped/stale stream warrants reopening the app.
            # This never makes the position itself valid or fresh.
            age = _optional_finite_float(result.get("snapshot_age_seconds"))
            return (result.get("stream_active") is not True or age is None
                    or age < 0.0 or age >= self.stream_stale_after_sec)
        status = result.get("status")
        if status in ("permission_denied", "provider_disabled", "request_failed", "unavailable"):
            return True
        if status == "host_timeout":
            return now - self._stream_started_monotonic >= self.stream_start_grace_seconds
        # The helper has no independent heartbeat. After a prolonged absence of
        # fresh fixes, retry even if an old JSON file survived an app termination.
        last_progress = self._stream_last_valid_monotonic
        if last_progress is None:
            last_progress = self._stream_started_monotonic
        return now - last_progress >= self.stream_stale_after_sec

    def _schedule_stream_retry(self, now: float) -> None:
        self._stream_request_id = None
        self._stream_serial = None
        self._next_retry_monotonic = now + self._retry_delay_seconds
        self._retry_delay_seconds = min(self.retry_max_seconds, self._retry_delay_seconds * 2.0)

    @staticmethod
    def _time_message(unix_ms: object):
        from builtin_interfaces.msg import Time
        value = int(unix_ms or 0)
        seconds, nanos = divmod(value * 1_000_000, 1_000_000_000)
        message = Time()
        message.sec = int(seconds)
        message.nanosec = int(nanos)
        return message if value > 0 else None

    @staticmethod
    def _gps_fix_state(result: dict, max_age_seconds: float,
                       now_unix_seconds: float):
        """Validate the actual source and acquisition time, not poll freshness."""
        if result.get("status") != "ok":
            return False, "no_gps", None
        if result.get("provider") != "gps":
            return False, "non_gps_rejected", None
        try:
            latitude = float(result["latitude"])
            longitude = float(result["longitude"])
            source_seconds = float(result["time_unix_ms"]) / 1000.0
        except (KeyError, TypeError, ValueError, OverflowError):
            return False, "invalid_gps", None
        if (not math.isfinite(latitude) or not -90.0 <= latitude <= 90.0
                or not math.isfinite(longitude) or not -180.0 <= longitude <= 180.0
                or not math.isfinite(source_seconds) or source_seconds <= 0.0):
            return False, "invalid_gps", None
        age = now_unix_seconds - source_seconds
        if not math.isfinite(age) or age < 0.0:
            return False, "invalid_gps_time", None
        if age > max_age_seconds:
            return False, "gps_expired", age
        return True, "gps_fix", age

    def _publish_result(self, result: dict, serial: str) -> None:
        with self._publish_lock:
            self._publish_result_locked(result, serial)

    def _publish_result_locked(self, result: dict, serial: str) -> None:
        status = str(result.get("status", "error"))
        provider = str(result.get("provider", ""))
        ok, reason, age = self._gps_fix_state(result, self.max_age_seconds, time.time())
        self._fix_expires_monotonic = (
            time.monotonic() + self.max_age_seconds - age if ok else None
        )
        fix = NavSatFix()
        fix.header.frame_id = self.frame_id
        # NO_FIX has no acquisition timestamp. A zero stamp also makes the
        # existing BufferManager flag the sample invalid, rather than caching
        # NaN coordinates as a valid observation with a fabricated timestamp.
        if ok:
            fix.header.stamp = self._time_message(result["time_unix_ms"])
        fix.status.status = NavSatStatus.STATUS_FIX if ok else NavSatStatus.STATUS_NO_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS if ok else 0
        if ok:
            fix.latitude = float(result["latitude"])
            fix.longitude = float(result["longitude"])
            altitude = _optional_finite_float(result.get("altitude_m"))
            fix.altitude = altitude if altitude is not None else float("nan")
            accuracy = _optional_finite_float(result.get("accuracy_m"))
            vertical_accuracy = _optional_finite_float(result.get("vertical_accuracy_m"))
            # Android accuracy_m is horizontal. Keep the 3-D covariance unknown
            # unless an independent vertical uncertainty is actually supplied.
            if (accuracy is not None and accuracy >= 0.0
                    and vertical_accuracy is not None and vertical_accuracy >= 0.0
                    and altitude is not None):
                fix.position_covariance[0] = accuracy * accuracy
                fix.position_covariance[4] = accuracy * accuracy
                fix.position_covariance[8] = vertical_accuracy * vertical_accuracy
                fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        else:
            fix.latitude = float("nan")
            fix.longitude = float("nan")
            fix.altitude = float("nan")
        self.fix_pub.publish(fix)
        level = DiagnosticStatus.OK if ok else DiagnosticStatus.WARN
        if status in ("permission_denied", "unavailable"):
            level = DiagnosticStatus.ERROR
        self.status.set(
            "GPS position available" if ok else {
                "non_gps_rejected": "network/non-GPS position rejected; no GPS fix",
                "gps_expired": "GPS position expired; no GPS fix",
                "invalid_gps_time": "invalid GPS acquisition time; no GPS fix",
                "invalid_gps": "invalid GPS position; no GPS fix",
            }.get(reason, str(result.get("message", "no GPS fix"))),
            level,
            status_values(
                status="ok" if ok else "no_fix",
                source_status=status,
                provider="gps" if ok else "",
                received_provider=provider,
                reason=reason,
                is_fresh=ok,
                age_seconds=age if age is not None else "",
                max_age_seconds=self.max_age_seconds,
                accuracy_m=result.get("accuracy_m", "") if ok else "",
                vertical_accuracy_m=result.get("vertical_accuracy_m", "") if ok else "",
                is_mock=result.get("is_mock", ""),
                adb_serial=serial,
            ),
        )

    def _publish_status(self) -> None:
        with self._publish_lock:
            if (self._fix_expires_monotonic is not None
                    and time.monotonic() >= self._fix_expires_monotonic):
                self._publish_result_locked({
                    "status": "expired", "provider": "gps",
                    "message": "GPS update timed out; no GPS fix",
                }, self.serial or "")
            self.status.publish()


def main(args=None) -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = PhoneGpsNode(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
