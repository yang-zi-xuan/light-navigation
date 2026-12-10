"""Publish read-only Android walking-navigation snapshots as JSON Strings."""
from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .config import get_section, repo_root
from .node_utils import declare_config


class PhoneNavigationNode(Node):
    """Poll existing app state; never install, launch or control an Android app."""

    def __init__(self, config_path: Optional[str] = None):
        super().__init__("phone_navigation_node")
        config = declare_config(self, config_path)
        settings = get_section(config, "phone_navigation")
        self.serial = str(settings.get("serial", "")) or None
        self.poll_seconds = float(settings.get("poll_seconds", 1.0))
        self.max_snapshot_age_seconds = float(settings.get("max_snapshot_age_seconds", 5.0))
        self.max_location_age_seconds = float(settings.get("max_location_age_seconds", 5.0))
        self.max_accuracy_m = float(settings.get("max_accuracy_m", 50.0))
        for key in ("poll_seconds", "max_snapshot_age_seconds", "max_location_age_seconds", "max_accuracy_m"):
            if not math.isfinite(getattr(self, key)) or getattr(self, key) <= 0:
                raise ValueError("phone_navigation." + key + " must be finite and positive")
        self.publisher = self.create_publisher(String, "/sensors/phone/navigation", 2)
        # This optional status is intentionally separate from supervisor's
        # required sensor streams: no key or no route must not stop collection.
        self.status_publisher = self.create_publisher(String, "/sensors/phone/navigation/status", 2)
        root = str(repo_root())
        if root not in sys.path:
            sys.path.insert(0, root)
        from phone_gps import read_navigation
        self.reader = read_navigation
        self._lock = threading.Lock()
        self._stopping = threading.Event()
        self._inflight = False
        self._result = self.reader.failure_snapshot("missing_state")
        self._received_monotonic = time.monotonic()
        self._last_publish = 0.0
        self._ready = self.create_guard_condition(self._publish_snapshot)
        self._poll_timer = self.create_timer(self.poll_seconds, self._request_poll)
        self._heartbeat_timer = self.create_timer(1.0, self._heartbeat)

    def _request_poll(self):
        with self._lock:
            if self._inflight or self._stopping.is_set():
                return
            self._inflight = True
        threading.Thread(target=self._poll, name="phone-navigation-read", daemon=True).start()

    def _heartbeat(self):
        if time.monotonic() - self._last_publish >= 1.0:
            self._publish_snapshot()

    def _publish_snapshot(self):
        now = time.monotonic()
        self._last_publish = now
        with self._lock:
            snapshot = self._result
            received = self._received_monotonic
        snapshot = self.reader.age_snapshot(snapshot, max(0.0, now - received),
                                             max_snapshot_age_seconds=self.max_snapshot_age_seconds,
                                             max_location_age_seconds=self.max_location_age_seconds)
        self.publisher.publish(String(data=json.dumps(snapshot, ensure_ascii=False, allow_nan=False)))
        status = {key: snapshot.get(key) for key in (
            "schema_version", "source", "status", "state", "ok", "fresh", "navigable", "message",
            "snapshot_age_seconds", "effective_location_age_seconds", "read_at_unix_ms")}
        coarse = snapshot.get("coarse_location")
        if isinstance(coarse, dict):
            status["coarse_location"] = {key: coarse.get(key) for key in (
                "enabled", "provider_id", "state", "status", "usable_for_visual_context",
                "snapshot_age_seconds", "effective_location_age_seconds", "map_status")}
        self.status_publisher.publish(String(data=json.dumps(status, ensure_ascii=False, allow_nan=False)))

    def _poll(self):
        try:
            result = self.reader.read_navigation(
                self.serial, max_snapshot_age_seconds=self.max_snapshot_age_seconds,
                max_location_age_seconds=self.max_location_age_seconds, max_accuracy_m=self.max_accuracy_m)
        except Exception:
            # Never relay raw transport errors or phone payloads into logs.
            result = self.reader.failure_snapshot("unavailable")
        with self._lock:
            if not self._stopping.is_set():
                self._result = result
                self._received_monotonic = time.monotonic()
                self._ready.trigger()
            self._inflight = False

    def destroy_node(self):
        with self._lock:
            self._stopping.set()
        return super().destroy_node()


def main(args=None):
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = PhoneNavigationNode(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
