"""ROS 2 node that samples configured normalized topics into ring buffers."""
from __future__ import annotations

import argparse
import json
import math
from typing import Any, Dict, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_hub_msgs.srv import GetBuffer
from sensor_hub_msgs.msg import BufferedSample
from std_msgs.msg import Bool
from sensor_msgs.msg import NavSatFix, NavSatStatus

from .config import active_streams, get_section, load_yaml
from .messages import SampleMeta
from .ring_buffer import RingBuffer
from .timestamp import message_sensor_timestamp, message_type_name, now_ns


def qos_from_config(value: Any, default_depth: int = 10) -> QoSProfile:
    value = value if isinstance(value, dict) else {}
    reliability = str(value.get("reliability", "best_effort")).lower()
    durability = str(value.get("durability", "volatile")).lower()
    history = str(value.get("history", "keep_last")).lower()
    return QoSProfile(
        history=HistoryPolicy.KEEP_ALL if history == "keep_all" else HistoryPolicy.KEEP_LAST,
        depth=max(1, int(value.get("depth", default_depth))),
        reliability=ReliabilityPolicy.RELIABLE if reliability == "reliable" else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if durability == "transient_local" else DurabilityPolicy.VOLATILE,
    )


class BufferManager(Node):
    """Subscribe to normalized topics and expose bounded Python snapshots."""

    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("sensor_buffer_manager")
        self.declare_parameter("config", config_path or "")
        configured = self.get_parameter("config").get_parameter_value().string_value
        self.config_path = configured or config_path
        self.config: Dict[str, Any] = load_yaml(self.config_path) if self.config_path else {}
        self.buffers: Dict[str, RingBuffer] = {}
        self._timestamp_sources: Dict[str, str] = {}
        self._subscriptions = []
        self._last_sensor_ns: Dict[str, int] = {}
        self._quality: Dict[str, Dict[str, Any]] = {}
        self._errors: Dict[str, str] = {}
        self._no_fix_streams = set()
        self._unbuffered_streams = set()
        self._streams = active_streams(self.config)
        self._stale_after = float(get_section(self.config, "buffer_manager").get("stale_after_sec", 2.0))
        # The lifecycle node publishes this latched state.  True by default
        # preserves the existing behaviour when buffer_manager is launched
        # without the lifecycle node (for example in an offline test).
        self._collection_active = True
        self._status_pub = self.create_publisher(DiagnosticArray, "/sensors/buffer/status", 10)
        self._service = self.create_service(GetBuffer, "/sensors/buffer/get", self._get_buffer)
        active_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._active_sub = self.create_subscription(
            Bool, "/sensors/system/active", self._on_active, active_qos
        )
        self._setup_streams()
        status_hz = float(get_section(self.config, "buffer_manager").get("status_hz", 1.0))
        self._status_timer = self.create_timer(1.0 / max(status_hz, 0.1), self.publish_status)

    def _setup_streams(self) -> None:
        streams = self._streams
        for name, spec in streams.items():
            if not isinstance(spec, dict):
                self.get_logger().warning("Ignoring invalid stream configuration: %s" % name)
                continue
            topic = str(spec.get("input_topic", ""))
            message_type = str(spec.get("message_type", ""))
            if not topic or not message_type:
                self.get_logger().error("Stream %s requires input_topic and message_type" % name)
                continue
            try:
                msg_class = get_message(message_type)
            except (AttributeError, ImportError, ModuleNotFoundError, ValueError) as error:
                message = "Cannot load %s (%s): %s" % (message_type, name, error)
                if bool(spec.get("required", False)):
                    raise ValueError(message)
                self.get_logger().warning(message)
                continue
            buffer_spec = spec.get("buffer", {}) if isinstance(spec.get("buffer", {}), dict) else {}
            capacity = int(buffer_spec.get("capacity", buffer_spec.get("max_items", 1)))
            retention = float(buffer_spec.get("retention_seconds", 0.0))
            try:
                self.buffers[name] = RingBuffer(
                    name=name,
                    capacity=capacity,
                    sample_hz=float(buffer_spec.get("sample_hz", 0.0)),
                    retention_seconds=retention,
                    max_bytes=int(buffer_spec.get("max_bytes", 0)),
                    drop_policy=str(buffer_spec.get("drop_policy", "drop_oldest")),
                    copy_values=bool(buffer_spec.get("copy_values", True)),
                )
            except (TypeError, ValueError) as error:
                raise ValueError("Invalid buffer configuration for %s: %s" % (name, error))
            self._quality[name] = {
                "timestamp_zero_count": 0,
                "timestamp_regression_count": 0,
                "last_time_source": "",
            }
            self._timestamp_sources[name] = str(spec.get("timestamp_source", "auto"))
            if buffer_spec.get("enabled", True) is False:
                self._unbuffered_streams.add(name)
                self.get_logger().info("Buffer disabled for %s; use direct topic %s" % (name, topic))
                continue
            qos = qos_from_config(spec.get("qos", {}), int(spec.get("qos_depth", 10)))
            subscription = self.create_subscription(
                msg_class,
                topic,
                lambda msg, stream=name, source=topic: self._callback(msg, stream, source),
                qos,
            )
            self._subscriptions.append(subscription)
            self.get_logger().info("Buffer %s <- %s [%s]" % (name, topic, message_type))

    def _on_active(self, message: Bool) -> None:
        self._collection_active = bool(message.data)
        self.get_logger().info(
            "buffer collection %s" % ("enabled" if self._collection_active else "paused")
        )

    def _callback(self, msg: Any, stream: str, source_topic: str) -> None:
        if not self._collection_active:
            return
        receive_ns = now_ns()
        configured_time_source = self._timestamp_sources.get(stream, "auto")
        if configured_time_source == "receive":
            sensor_ns, time_source = None, "receive"
        else:
            sensor_ns, time_source = message_sensor_timestamp(msg)
        quality = self._quality[stream]
        no_fix = isinstance(msg, NavSatFix) and msg.status.status < NavSatStatus.STATUS_FIX
        invalid_position = isinstance(msg, NavSatFix) and not no_fix and (
            not math.isfinite(msg.latitude) or not -90.0 <= msg.latitude <= 90.0
            or not math.isfinite(msg.longitude) or not -180.0 <= msg.longitude <= 180.0
        )
        wrong_gps_source = (
            isinstance(msg, NavSatFix) and stream == "phone_gps" and not no_fix
            and not (msg.status.service & NavSatStatus.SERVICE_GPS)
        )
        invalid_device_state = stream in ("pocket3_state", "pocket4_state") and not bool(getattr(msg, "valid", False))
        header = getattr(msg, "header", None)
        stamp = getattr(header, "stamp", None)
        zero_stamp = (
            configured_time_source != "receive"
            and not no_fix
            and stamp is not None
            and int(getattr(stamp, "sec", 0)) == 0
            and int(getattr(stamp, "nanosec", 0)) == 0
        )
        if zero_stamp:
            quality["timestamp_zero_count"] += 1
        previous = self._last_sensor_ns.get(stream)
        regressed = not no_fix and sensor_ns is not None and previous is not None and sensor_ns < previous
        if regressed:
            quality["timestamp_regression_count"] += 1
        valid = not (zero_stamp or regressed or no_fix or invalid_position or wrong_gps_source or invalid_device_state)
        if valid and sensor_ns is not None:
            self._last_sensor_ns[stream] = sensor_ns
        quality["last_time_source"] = time_source
        self._no_fix_streams.discard(stream)
        if no_fix:
            self._no_fix_streams.add(stream)
            self._errors[stream] = "no valid GPS fix"
            self.buffers[stream].set_error(self._errors[stream])
        elif invalid_position:
            self._errors[stream] = "invalid GPS coordinates"
            self.buffers[stream].set_error(self._errors[stream])
        elif wrong_gps_source:
            self._errors[stream] = "non-GPS position rejected"
            self.buffers[stream].set_error(self._errors[stream])
        elif invalid_device_state:
            self._errors[stream] = "Pocket 3 control feedback is unavailable"
            self.buffers[stream].set_error(self._errors[stream])
        elif regressed:
            valid = False
            self._errors[stream] = "sensor timestamp regressed"
            self.buffers[stream].set_error(self._errors[stream])
        elif zero_stamp:
            self._errors[stream] = "zero sensor timestamp"
            self.buffers[stream].set_error(self._errors[stream])
        else:
            self._errors.pop(stream, None)
            self.buffers[stream].set_error("")
        meta = SampleMeta(
            source_topic=source_topic,
            message_type=message_type_name(msg),
            sensor_timestamp_ns=sensor_ns,
            receive_timestamp_ns=receive_ns,
            sequence=0,
            valid=valid,
            time_source=time_source,
        )
        try:
            self.buffers[stream].append(msg, meta)
        except Exception as error:  # keep a broken stream from stopping other sensors
            self.buffers[stream].set_error(str(error))
            self._errors[stream] = str(error)

    def latest(self, stream: str, max_age_seconds: Optional[float] = None):
        return self.buffers[stream].latest(max_age_seconds)

    def last_n(self, stream: str, count: int):
        return self.buffers[stream].last_n(count)

    def range(self, stream: str, start_ns: Optional[int] = None, end_ns: Optional[int] = None):
        return self.buffers[stream].range(start_ns, end_ns)

    def nearest(self, stream: str, timestamp_ns: int, max_delta_ns: Optional[int] = None):
        return self.buffers[stream].nearest(timestamp_ns, max_delta_ns)

    def status(self) -> Dict[str, dict]:
        return {
            name: dict(buffer.stats().as_dict(), buffering_enabled=name not in self._unbuffered_streams,
                       **self._quality.get(name, {}))
            for name, buffer in self.buffers.items()
        }

    def publish_status(self) -> None:
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        for name, buffer in self.buffers.items():
            stats = dict(buffer.stats().as_dict(), **self._quality.get(name, {}))
            stats["collection_active"] = self._collection_active
            stats["buffering_enabled"] = name not in self._unbuffered_streams
            status = DiagnosticStatus()
            status.name = "sensor_hub/buffer/" + name
            status.hardware_id = "sensor_hub"
            status.level = DiagnosticStatus.OK if stats["size"] else DiagnosticStatus.WARN
            status.message = "receiving" if stats["size"] else "waiting for data"
            status.values = [KeyValue(key=str(key), value=json.dumps(value, ensure_ascii=False))
                             for key, value in stats.items()]
            if name in self._unbuffered_streams:
                status.level = DiagnosticStatus.OK
                status.message = "buffer disabled; image published directly"
            elif not self._collection_active:
                status.level = DiagnosticStatus.OK
                status.message = "collection paused"
            elif name in self._errors:
                status.level = DiagnosticStatus.WARN if name in self._no_fix_streams else DiagnosticStatus.ERROR
                status.message = self._errors[name]
            elif stats["size"]:
                age = stats["latest_age_seconds"]
                timeout = float(self._streams.get(name, {}).get("stale_after_sec", self._stale_after))
                if stats["latest_valid"] is False:
                    status.level = DiagnosticStatus.ERROR
                    status.message = "latest sample is invalid"
                elif age is None or age > timeout:
                    status.level = DiagnosticStatus.WARN
                    status.message = "data stream is stale"
            message.status.append(status)
        self._status_pub.publish(message)

    def _get_buffer(self, request: GetBuffer.Request, response: GetBuffer.Response):
        if request.stream_name in self._unbuffered_streams:
            response.success = False
            response.error = "buffer disabled; subscribe directly to " + self._streams[request.stream_name]["input_topic"]
            return response
        buffer = self.buffers.get(request.stream_name)
        if buffer is None:
            response.success = False
            response.error = "unknown stream: {}".format(request.stream_name)
            return response
        query = request.query or "latest"
        if query == "latest":
            sample = buffer.latest(request.max_age_seconds if request.has_max_age else None)
            samples = [sample] if sample is not None else []
        elif query == "last_n":
            if request.count < 0:
                response.success = False
                response.error = "count must be >= 0"
                return response
            samples = list(buffer.last_n(int(request.count)))
        elif query == "range":
            if (request.has_start_timestamp and request.has_end_timestamp
                    and request.start_timestamp_ns > request.end_timestamp_ns):
                response.success = False
                response.error = "start timestamp must be <= end timestamp"
                return response
            samples = list(buffer.range(
                request.start_timestamp_ns if request.has_start_timestamp else None,
                request.end_timestamp_ns if request.has_end_timestamp else None,
            ))
        elif query == "nearest":
            if not request.has_target_timestamp:
                response.success = False
                response.error = "nearest query requires target_timestamp_ns"
                return response
            if request.has_max_age and request.max_age_seconds < 0:
                response.success = False
                response.error = "max_age_seconds must be >= 0"
                return response
            sample = buffer.nearest(
                int(request.target_timestamp_ns),
                int(request.max_age_seconds * 1e9) if request.has_max_age else None,
            )
            samples = [sample] if sample is not None else []
        else:
            response.success = False
            response.error = "unsupported query: {}".format(query)
            return response
        for snapshot in samples:
            message = BufferedSample()
            meta = snapshot.meta
            message.stream_name = request.stream_name
            message.source_topic = meta.source_topic
            message.message_type = meta.message_type
            message.time_source = meta.time_source
            message.sensor_timestamp_valid = meta.sensor_timestamp_ns is not None
            message.sensor_timestamp_ns = int(meta.sensor_timestamp_ns or 0)
            message.receive_timestamp_ns = int(meta.receive_timestamp_ns)
            message.sequence = int(meta.sequence)
            message.valid = bool(meta.valid)
            message.age_seconds = float(snapshot.age_seconds)
            try:
                message.serialized_data = list(serialize_message(snapshot.data))
            except Exception as error:
                response.success = False
                response.error = "cannot serialize {}: {}".format(request.stream_name, error)
                return response
            response.samples.append(message)
        response.success = True
        response.error = ""
        return response


def main(args=None) -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = BufferManager(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
