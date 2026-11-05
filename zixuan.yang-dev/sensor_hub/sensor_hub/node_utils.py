"""ROS node utilities shared by the device adapters."""
from __future__ import annotations

import json
import math
import threading
from typing import Any, Dict, Optional

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from .config import get_section, load_yaml
from .health import diagnostic


def qos_profile(spec: Any, default_depth: int = 10) -> QoSProfile:
    spec = spec if isinstance(spec, dict) else {}
    return QoSProfile(
        history=HistoryPolicy.KEEP_ALL if str(spec.get("history", "keep_last")) == "keep_all" else HistoryPolicy.KEEP_LAST,
        depth=max(1, int(spec.get("depth", default_depth))),
        reliability=ReliabilityPolicy.RELIABLE if str(spec.get("reliability", "best_effort")) == "reliable" else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if str(spec.get("durability", "volatile")) == "transient_local" else DurabilityPolicy.VOLATILE,
    )


def declare_config(node: Any, default_path: Optional[str] = None) -> Dict[str, Any]:
    node.declare_parameter("config", default_path or "")
    value = node.get_parameter("config").get_parameter_value().string_value
    path = value or default_path
    return load_yaml(path) if path else {}


class StatusPublisher:
    """Publish one diagnostic status without coupling adapters to a custom msg package."""

    def __init__(self, node: Any, name: str, topic: str, hardware_id: str = "sensor_hub") -> None:
        self.node = node
        self.name = name
        self.hardware_id = hardware_id
        self.publisher = node.create_publisher(DiagnosticArray, topic, 10)
        self._lock = threading.Lock()
        self._status = diagnostic(name, "initializing", DiagnosticStatus.WARN, hardware_id=hardware_id)

    def set(self, message: str, level: int = DiagnosticStatus.OK, values: Optional[Dict[str, Any]] = None) -> None:
        status = diagnostic(self.name, message, level, values, self.hardware_id)
        with self._lock:
            self._status = status

    def publish(self) -> None:
        with self._lock:
            status = self._status
        array = DiagnosticArray()
        array.header.stamp = self.node.get_clock().now().to_msg()
        array.status.append(status)
        self.publisher.publish(array)


def _json_safe(value: Any) -> Any:
    """Convert ROS/NumPy values into values accepted by JSON diagnostics.

    Unitree messages commonly expose arrays as NumPy objects.  Diagnostic
    values are strings, so one unexpected array must never be able to stop a
    sensor callback or terminate the launch.
    """
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else str(value)
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    tolist = getattr(value, "tolist", None)
    if callable(tolist):
        try:
            return _json_safe(tolist())
        except Exception:
            pass
    item = getattr(value, "item", None)
    if callable(item):
        try:
            return _json_safe(item())
        except Exception:
            pass
    return str(value)


def status_values(**values: Any):
    return {key: json.dumps(_json_safe(value), ensure_ascii=False) if not isinstance(value, str)
            else value for key, value in values.items()}
