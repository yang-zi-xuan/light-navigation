"""Bridge existing Livox ROS 2 topics to stable normalized names."""
from __future__ import annotations

import argparse
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2

from .config import get_section
from .node_utils import StatusPublisher, declare_config, qos_profile, status_values
from .stream_health import StreamHealth


class LivoxNode(Node):
    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("livox_sensor_node")
        config = declare_config(self, config_path)
        topics = get_section(config, "topics")
        self.points_topic = str(topics.get("livox_points", "/utlidar/cloud_livox_mid360"))
        self.imu_topic = str(topics.get("livox_imu", "/utlidar/imu_livox_mid360"))
        qoses = get_section(config, "qos")
        self.points_pub = self.create_publisher(PointCloud2, "/sensors/livox/points", qos_profile(qoses.get("pointcloud", {"depth": 2})))
        self.imu_pub = self.create_publisher(Imu, "/sensors/livox/imu", qos_profile(qoses.get("imu", {"depth": 20})))
        self.status = StatusPublisher(self, "sensor_hub/livox", "/sensors/livox/status", "livox")
        self._points_count = 0
        self._imu_count = 0
        self._health = StreamHealth(("points", "imu"), get_section(config, "livox").get("stale_after_sec", 2.0))
        self._points_frame_id = ""
        self._points_size = 0
        self._points_sub = self.create_subscription(PointCloud2, self.points_topic, self._points_callback,
                                                     qos_profile(qoses.get("pointcloud", {"depth": 2})))
        self._imu_sub = self.create_subscription(Imu, self.imu_topic, self._imu_callback,
                                                 qos_profile(qoses.get("imu", {"depth": 20})))
        self._status_timer = self.create_timer(1.0, self._publish_status)

    def _points_callback(self, msg: PointCloud2) -> None:
        self._points_count += 1
        self.points_pub.publish(msg)
        self._health.received("points")
        self._points_size = int(msg.width) * int(msg.height)
        self._points_frame_id = msg.header.frame_id
        self._update_status()

    def _imu_callback(self, msg: Imu) -> None:
        self._imu_count += 1
        self.imu_pub.publish(msg)
        self._health.received("imu")
        self._update_status()

    def _update_status(self) -> None:
        message, unavailable, health = self._health.snapshot()
        self.status.set(message, DiagnosticStatus.WARN if unavailable else DiagnosticStatus.OK,
                        status_values(points_messages=self._points_count, imu_messages=self._imu_count,
                                      points=self._points_size, frame_id=self._points_frame_id, **health))

    def _publish_status(self) -> None:
        self._update_status()
        self.status.publish()


def main(args=None) -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = LivoxNode(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
