"""Normalize a configured nav_msgs/Odometry source."""
from __future__ import annotations

import argparse
import math
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosidl_runtime_py.utilities import get_message

from .config import get_section
from .node_utils import StatusPublisher, declare_config, qos_profile, status_values
from .stream_health import StreamHealth


class OdometryNode(Node):
    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("odometry_sensor_node")
        config = declare_config(self, config_path)
        topics = get_section(config, "topics")
        settings = get_section(config, "odometry")
        self.source_topic = str(settings.get("source_topic", topics.get("odometry", "/dog_odom")))
        self.source_type = str(settings.get("source_type", "nav_msgs/msg/Odometry"))
        self.output_topic = str(settings.get("output_topic", "/sensors/odometry/filtered"))
        qos = get_section(config, "qos").get("default", {"depth": 20})
        self.pub = self.create_publisher(Odometry, self.output_topic, qos_profile(qos))
        self.status = StatusPublisher(self, "sensor_hub/odometry", "/sensors/odometry/status", "odometry")
        self._count = 0
        self._last_stamp = None
        self._health = StreamHealth(("odometry",), settings.get("stale_after_sec", 2.0))
        self._last_timestamp_valid = False
        self._last_frame_id = ""
        self._last_received_stamp = None
        # Input publishers may offer BEST_EFFORT while normalized output keeps
        # the existing qos.default policy. Omission preserves previous behavior.
        source_qos = settings.get("source_qos", qos)
        source_class = get_message(self.source_type)
        self._sub = self.create_subscription(source_class, self.source_topic, self._callback, qos_profile(source_qos))
        self._status_timer = self.create_timer(1.0, self._publish_status)

    def _callback(self, msg) -> None:
        if isinstance(msg, Odometry):
            output = msg
        else:
            output = self._convert_generic(msg)
        self._publish(output)

    def _publish(self, msg: Odometry) -> None:
        stamp = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        valid = stamp > 0 and (self._last_stamp is None or stamp >= self._last_stamp)
        if stamp > 0 and (self._last_stamp is None or stamp >= self._last_stamp):
            self._last_stamp = stamp
        self._count += 1
        self.pub.publish(msg)
        self._health.received("odometry")
        self._last_timestamp_valid = valid
        self._last_frame_id = msg.header.frame_id
        self._last_received_stamp = stamp
        self._update_status()

    def _convert_generic(self, source) -> Odometry:
        """Best-effort adapter for Unitree sport/odom state messages.

        The exact Unitree custom message differs between robot generations, so
        this conversion uses the common position/velocity fields and leaves
        unavailable covariance values at zero.  A configured nav_msgs/Odometry
        source remains the preferred path.
        """
        output = Odometry()
        output.header.stamp = self.get_clock().now().to_msg()
        output.header.frame_id = "odom"
        output.child_frame_id = "base_link"
        # Unitree IMU quaternions are ordered w, x, y, z.
        quaternion = list(getattr(getattr(source, "imu_state", None), "quaternion", []))
        if len(quaternion) >= 4:
            values = [float(value) for value in quaternion[:4]]
            norm = math.sqrt(sum(value * value for value in values))
            if math.isfinite(norm) and norm > 0:
                orientation = output.pose.pose.orientation
                orientation.w, orientation.x, orientation.y, orientation.z = [value / norm for value in values]
        position = list(getattr(source, "position", []))
        velocity = list(getattr(source, "velocity", []))
        if len(position) >= 3:
            output.pose.pose.position.x = float(position[0])
            output.pose.pose.position.y = float(position[1])
            output.pose.pose.position.z = float(position[2])
        if len(velocity) >= 3:
            output.twist.twist.linear.x = float(velocity[0])
            output.twist.twist.linear.y = float(velocity[1])
            output.twist.twist.linear.z = float(velocity[2])
        yaw_speed = getattr(source, "yaw_speed", None)
        if yaw_speed is not None:
            output.twist.twist.angular.z = float(yaw_speed)
        return output

    def _update_status(self) -> None:
        message, unavailable, health = self._health.snapshot()
        if not unavailable and not self._last_timestamp_valid:
            message = "invalid timestamp"
        self.status.set(message, DiagnosticStatus.WARN if unavailable or not self._last_timestamp_valid else DiagnosticStatus.OK,
                        status_values(source_topic=self.source_topic, messages=self._count,
                                      timestamp_ns=self._last_received_stamp, frame_id=self._last_frame_id, **health))

    def _publish_status(self) -> None:
        self._update_status()
        self.status.publish()


def main(args=None) -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = OdometryNode(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
