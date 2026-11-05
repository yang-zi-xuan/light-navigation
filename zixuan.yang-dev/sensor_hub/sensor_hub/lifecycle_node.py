"""Topic-driven collection lifecycle and on-demand multi-stream observation."""
from __future__ import annotations

import argparse
import json
import threading
import time
import uuid
from typing import Any, Dict, List, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_hub_msgs.msg import SystemCommand, SystemObservation
from sensor_hub_msgs.srv import GetBuffer
from std_msgs.msg import Bool

from .config import buffered_streams, get_section
from .node_utils import declare_config


class LifecycleNode(Node):
    """Coordinate start/observe/stop without touching external robot drivers.

    ``/sensors/system/command`` is the only command input.  BufferManager
    receives the latched ``/sensors/system/active`` flag, so stopping a
    collection session stops new buffer writes while the already running
    adapters and external DDS publishers remain untouched.
    """

    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("sensor_hub_lifecycle")
        self.config = declare_config(self, config_path)
        self.streams = buffered_streams(self.config)
        self._lock = threading.RLock()
        self._active = True
        self._session_id = self._new_session_id()
        self._session_start_ns = time.time_ns()
        self._last_request_id = ""
        self._last_operation = "startup"
        self._last_result = True
        self._last_error = ""
        self._last_missing: List[str] = []
        self._last_stale: List[str] = []

        command_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._command_sub = self.create_subscription(
            SystemCommand, "/sensors/system/command", self._on_command, command_qos
        )
        self._active_pub = self.create_publisher(Bool, "/sensors/system/active", latched_qos)
        self._status_pub = self.create_publisher(
            DiagnosticArray, "/sensors/system/lifecycle_status", 10
        )
        self._observation_pub = self.create_publisher(
            SystemObservation, "/sensors/system/observation", 10
        )
        self._buffer_client = self.create_client(GetBuffer, "/sensors/buffer/get")
        self._publish_active()
        self._publish_status()
        self._timer = self.create_timer(1.0, self._publish_status)

    @staticmethod
    def _new_session_id() -> str:
        return uuid.uuid4().hex

    def _publish_active(self) -> None:
        message = Bool()
        message.data = self._active
        self._active_pub.publish(message)

    @staticmethod
    def _request_id(command: SystemCommand) -> str:
        return command.request_id.strip() or uuid.uuid4().hex

    def _on_command(self, command: SystemCommand) -> None:
        request_id = self._request_id(command)
        if command.command == SystemCommand.START:
            with self._lock:
                if not self._active:
                    self._session_id = self._new_session_id()
                    self._session_start_ns = time.time_ns()
                self._active = True
                self._last_request_id = request_id
                self._last_operation = "start"
                self._last_result = True
                self._last_error = ""
                self._last_missing = []
                self._last_stale = []
            self._publish_active()
            self._publish_status()
            return
        if command.command == SystemCommand.STOP:
            with self._lock:
                self._active = False
                self._last_request_id = request_id
                self._last_operation = "stop"
                self._last_result = True
                self._last_error = ""
                self._last_missing = []
                self._last_stale = []
            self._publish_active()
            self._publish_status()
            return
        if command.command == SystemCommand.OBSERVE:
            self._observe(command, request_id)
            return
        with self._lock:
            self._last_request_id = request_id
            self._last_operation = "unknown"
            self._last_result = False
            self._last_error = "unsupported command: {}".format(command.command)
        self._publish_status()

    def _observe(self, command: SystemCommand, request_id: str) -> None:
        with self._lock:
            active = self._active
            session_id = self._session_id
        names = [name for name in command.stream_names if name in self.streams]
        if not command.stream_names:
            names = list(self.streams.keys())
        unknown = [name for name in command.stream_names if name not in self.streams]
        if command.has_max_age and command.max_age_seconds < 0:
            self._publish_observation(
                request_id, session_id, [], [], [], False,
                "max_age_seconds must be >= 0"
            )
            return
        if command.stream_names and not names:
            self._publish_observation(
                request_id, session_id, [], unknown, [], False,
                "no buffered stream matched; unbuffered images must be read from their ROS topic"
            )
            return
        if not active:
            self._publish_observation(
                request_id, session_id, [], names, [], False,
                "collection is stopped; publish START before OBSERVE"
            )
            return
        if not self._buffer_client.wait_for_service(timeout_sec=0.1):
            self._publish_observation(
                request_id, session_id, [], names, [], False,
                "/sensors/buffer/get is unavailable"
            )
            return

        pending = {
            "request_id": request_id,
            "session_id": session_id,
            "session_start_ns": self._session_start_ns,
            "names": names,
            "remaining": len(names),
            "samples": [],
            "missing": list(unknown),
            "stale": [],
            "max_age": (float(command.max_age_seconds)
                        if command.has_max_age and command.max_age_seconds >= 0 else None),
            "error": "",
        }
        for name in names:
            request = GetBuffer.Request()
            request.stream_name = name
            request.query = "latest"
            if pending["max_age"] is not None:
                request.has_max_age = True
                request.max_age_seconds = pending["max_age"]
            future = self._buffer_client.call_async(request)
            future.add_done_callback(
                lambda completed, stream=name, state=pending: self._observe_result(
                    completed, stream, state
                )
            )

    def _observe_result(self, future: Any, stream: str, state: Dict[str, Any]) -> None:
        try:
            response = future.result()
            if response is None or not response.success:
                state["missing"].append(stream)
                if response is not None and response.error and not state["error"]:
                    state["error"] = response.error
            elif response.samples:
                sample = response.samples[0]
                if int(sample.receive_timestamp_ns) < state["session_start_ns"]:
                    state["missing"].append(stream)
                else:
                    state["samples"].append(sample)
            elif state["max_age"] is not None:
                state["stale"].append(stream)
            else:
                state["missing"].append(stream)
        except Exception as error:  # one unavailable stream must not break observe
            state["missing"].append(stream)
            if not state["error"]:
                state["error"] = str(error)
        state["remaining"] -= 1
        if state["remaining"] == 0:
            error = state["error"]
            if state["missing"] or state["stale"]:
                error = error or "one or more streams have no current sample"
            self._publish_observation(
                state["request_id"], state["session_id"], state["samples"],
                state["missing"], state["stale"], not bool(error), error
            )

    def _publish_observation(
        self, request_id: str, session_id: str, samples: List[Any],
        missing: List[str], stale: List[str], success: bool, error: str
    ) -> None:
        message = SystemObservation()
        message.header.stamp = self.get_clock().now().to_msg()
        message.request_id = request_id
        message.session_id = session_id
        message.success = bool(success)
        message.error = error or ""
        message.samples = list(samples)
        message.missing_streams = sorted(set(missing))
        message.stale_streams = sorted(set(stale))
        self._observation_pub.publish(message)
        with self._lock:
            self._last_request_id = request_id
            self._last_operation = "observe"
            self._last_result = bool(success)
            self._last_error = error or ""
            self._last_missing = list(message.missing_streams)
            self._last_stale = list(message.stale_streams)
        self._publish_status()

    def _publish_status(self) -> None:
        with self._lock:
            values = {
                "active": self._active,
                "session_id": self._session_id,
                "request_id": self._last_request_id,
                "operation": self._last_operation,
                "success": self._last_result,
                "missing_streams": self._last_missing,
                "stale_streams": self._last_stale,
                "error": self._last_error,
            }
            level = DiagnosticStatus.OK if self._last_result else DiagnosticStatus.ERROR
            if self._active and self._last_operation == "startup":
                message_text = "collection active"
            elif not self._active:
                message_text = "collection stopped"
            else:
                message_text = self._last_operation
        status = DiagnosticStatus()
        status.name = "sensor_hub/lifecycle"
        status.hardware_id = "sensor_hub"
        status.level = level
        status.message = message_text
        status.values = [
            KeyValue(key=str(key), value=json.dumps(value, ensure_ascii=False))
            for key, value in values.items()
        ]
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status.append(status)
        self._status_pub.publish(message)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = LifecycleNode(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
