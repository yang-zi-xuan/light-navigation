"""Synchronous ROS client for typed sensor buffer snapshots.

Call these methods from a thread that is not already spinning this node.  The
returned snapshots own their deserialized ROS message objects.
"""
from __future__ import annotations

import json
import time
from typing import Any, Dict, Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_hub_msgs.srv import GetBuffer

from .messages import SampleMeta, Snapshot


class SensorHubClient(Node):
    """Read latest or historical typed samples from a running Buffer Manager."""

    def __init__(self, service_name: str = "/sensors/buffer/get",
                 status_topic: str = "/sensors/buffer/status") -> None:
        super().__init__("sensor_hub_client")
        self._service = self.create_client(GetBuffer, service_name)
        self._status_message: Optional[DiagnosticArray] = None
        self._status_sub = self.create_subscription(
            DiagnosticArray, status_topic, self._on_status, 10
        )

    def _on_status(self, message: DiagnosticArray) -> None:
        self._status_message = message

    def _query(self, stream: str, query: str, timeout_sec: float = 3.0,
               count: int = 1, start_ns: Optional[int] = None,
               end_ns: Optional[int] = None, target_ns: Optional[int] = None,
               max_age_seconds: Optional[float] = None) -> Tuple[Snapshot, ...]:
        if query not in ("latest", "last_n", "range", "nearest"):
            raise ValueError("unsupported buffer query: %s" % query)
        if query == "last_n" and count < 0:
            raise ValueError("count must be >= 0")
        if start_ns is not None and end_ns is not None and start_ns > end_ns:
            raise ValueError("start_ns must be <= end_ns")
        if query == "nearest" and target_ns is None:
            raise ValueError("nearest query requires target_ns")
        if max_age_seconds is not None and max_age_seconds < 0:
            raise ValueError("max_age_seconds must be >= 0")
        if not self._service.wait_for_service(timeout_sec=timeout_sec):
            raise RuntimeError("/sensors/buffer/get service is unavailable")

        request = GetBuffer.Request()
        request.stream_name = stream
        request.query = query
        request.count = int(count)
        if start_ns is not None:
            request.has_start_timestamp = True
            request.start_timestamp_ns = int(start_ns)
        if end_ns is not None:
            request.has_end_timestamp = True
            request.end_timestamp_ns = int(end_ns)
        if target_ns is not None:
            request.has_target_timestamp = True
            request.target_timestamp_ns = int(target_ns)
        if max_age_seconds is not None:
            request.has_max_age = True
            request.max_age_seconds = float(max_age_seconds)

        future = self._service.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        if not future.done():
            raise RuntimeError("buffer service request timed out")
        response = future.result()
        if response is None or not response.success:
            raise RuntimeError(response.error if response else "buffer request failed")

        snapshots = []
        for item in response.samples:
            message_class = get_message(item.message_type)
            data = deserialize_message(bytes(item.serialized_data), message_class)
            sensor_ns = int(item.sensor_timestamp_ns) if item.sensor_timestamp_valid else None
            meta = SampleMeta(
                source_topic=item.source_topic,
                message_type=item.message_type,
                sensor_timestamp_ns=sensor_ns,
                receive_timestamp_ns=int(item.receive_timestamp_ns),
                sequence=int(item.sequence),
                valid=bool(item.valid),
                time_source=item.time_source or "receive",
            )
            snapshots.append(Snapshot(data, meta, float(item.age_seconds)))
        return tuple(snapshots)

    def latest(self, stream: str, max_age_seconds: Optional[float] = None,
               timeout_sec: float = 3.0) -> Optional[Snapshot]:
        result = self._query(stream, "latest", timeout_sec=timeout_sec,
                             max_age_seconds=max_age_seconds)
        return result[0] if result else None

    def last_n(self, stream: str, count: int, timeout_sec: float = 3.0) -> Tuple[Snapshot, ...]:
        return self._query(stream, "last_n", timeout_sec=timeout_sec, count=count)

    def range(self, stream: str, start_ns: Optional[int] = None,
              end_ns: Optional[int] = None, timeout_sec: float = 3.0) -> Tuple[Snapshot, ...]:
        return self._query(stream, "range", timeout_sec=timeout_sec,
                           start_ns=start_ns, end_ns=end_ns)

    def nearest(self, stream: str, timestamp_ns: int,
                max_delta_seconds: Optional[float] = None,
                timeout_sec: float = 3.0) -> Optional[Snapshot]:
        result = self._query(stream, "nearest", timeout_sec=timeout_sec,
                             target_ns=timestamp_ns,
                             max_age_seconds=max_delta_seconds)
        return result[0] if result else None

    def status(self, timeout_sec: float = 2.0) -> Dict[str, dict]:
        deadline = time.monotonic() + max(0.0, timeout_sec)
        while rclpy.ok() and self._status_message is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
        if self._status_message is None:
            return {}
        result: Dict[str, dict] = {}
        for status in self._status_message.status:
            values: Dict[str, Any] = {}
            for item in status.values:
                try:
                    values[item.key] = json.loads(item.value)
                except (TypeError, ValueError):
                    values[item.key] = item.value
            result[status.name] = {
                "level": status.level,
                "message": status.message,
                "values": values,
            }
        return result
