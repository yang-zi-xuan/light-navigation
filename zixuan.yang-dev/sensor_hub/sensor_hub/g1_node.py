"""Normalize Unitree G1 state and IMU messages."""
from __future__ import annotations

import argparse
import time
from typing import Any, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.node import Node
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Imu, JointState

from .config import get_section
from .node_utils import StatusPublisher, declare_config, qos_profile, status_values
from .stream_health import StreamHealth


def _load_unitree_messages(family: str, lowstate_type: Optional[str] = None,
                           imu_type: Optional[str] = None):
    default_lowstate = default_imu = None
    if not lowstate_type or not imu_type:
        if family == "go":
            from unitree_go.msg import IMUState as default_imu, LowState as default_lowstate
        else:
            from unitree_hg.msg import IMUState as default_imu, LowState as default_lowstate
    return (get_message(lowstate_type) if lowstate_type else default_lowstate,
            get_message(imu_type) if imu_type else default_imu)


class G1Node(Node):
    def __init__(self, config_path: Optional[str] = None) -> None:
        super().__init__("g1_sensor_node")
        config = declare_config(self, config_path)
        topics = get_section(config, "topics")
        g1_settings = get_section(config, "g1")
        self.family = str(g1_settings.get("family", "hg"))
        self.lowstate_type = str(g1_settings.get("lowstate_type", "")) or None
        self.imu_type = str(g1_settings.get("imu_type", "")) or None
        self.lowstate_topic = str(topics.get("g1_lowstate", "/lowstate"))
        self.imu_topic = str(topics.get("g1_imu", "/secondary_imu"))
        self.joint_names = list(get_section(config, "g1").get("joint_names", []))
        self.imu_fallback_timeout_ns = int(
            float(get_section(config, "g1").get("imu_fallback_timeout_sec", 1.0)) * 1e9
        )
        qoses = get_section(config, "qos")
        self.imu_pub = self.create_publisher(Imu, "/sensors/g1/imu", qos_profile(qoses.get("imu", {"depth": 20})))
        self.joint_pub = self.create_publisher(JointState, "/sensors/g1/joint_states", qos_profile(qoses.get("default", {"depth": 10})))
        self.status = StatusPublisher(self, "sensor_hub/g1", "/sensors/g1/status", "g1")
        self._lowstate_sub = None
        self._imu_sub = None
        self._last_lowstate = 0
        self._last_imu = 0
        self._independent_imu_received = False
        self._health = StreamHealth(("joint_states", "imu"), g1_settings.get("stale_after_sec", 2.0))
        self._status_details = {}
        self._imu_source = ""
        self._message_error = None
        try:
            lowstate_class, imu_class = _load_unitree_messages(self.family, self.lowstate_type, self.imu_type)
            self._lowstate_sub = self.create_subscription(lowstate_class, self.lowstate_topic, self._lowstate_callback,
                                                          qos_profile(qoses.get("default", {"depth": 20})))
            self._imu_sub = self.create_subscription(imu_class, self.imu_topic, self._imu_callback,
                                                     qos_profile(qoses.get("imu", {"depth": 20})))
        except (ImportError, ModuleNotFoundError) as error:
            self._message_error = "Unitree message package unavailable: " + str(error)
            self.status.set("Unitree message package unavailable: " + str(error), DiagnosticStatus.ERROR)
            self.get_logger().error(str(error))
        self._status_timer = self.create_timer(1.0, self._publish_status)

    def _header_stamp(self, msg: Any):
        header = getattr(msg, "header", None)
        return getattr(header, "stamp", None) if header is not None else self.get_clock().now().to_msg()

    def _imu_message(self, source: Any, stamp: Any) -> Imu:
        imu = Imu()
        imu.header.stamp = stamp or self.get_clock().now().to_msg()
        imu.header.frame_id = "g1_imu_link"
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity_covariance[0] = -1.0
        imu.linear_acceleration_covariance[0] = -1.0
        values = getattr(source, "quaternion", [])
        if len(values) >= 4:
            imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = [float(v) for v in values[:4]]
            imu.orientation_covariance[0] = 0.0
        values = getattr(source, "gyroscope", [])
        if len(values) >= 3:
            imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = [float(v) for v in values[:3]]
            imu.angular_velocity_covariance[0] = 0.0
        values = getattr(source, "accelerometer", [])
        if len(values) >= 3:
            imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = [float(v) for v in values[:3]]
            imu.linear_acceleration_covariance[0] = 0.0
        return imu

    def _imu_callback(self, msg: Any) -> None:
        self._last_imu = time.monotonic_ns()
        self._independent_imu_received = True
        self._health.received("imu")
        self._imu_source = self.imu_topic
        if isinstance(msg, Imu):
            self.imu_pub.publish(msg)
            self._status_details.update(source_topic=self.imu_topic, family=self.family,
                                        message_type="sensor_msgs/msg/Imu")
            self._update_status()
            return
        source = getattr(msg, "imu_state", msg)
        self.imu_pub.publish(self._imu_message(source, self._header_stamp(msg)))
        self._status_details.update(source_topic=self.imu_topic, family=self.family)
        self._update_status()

    def _lowstate_callback(self, msg: Any) -> None:
        self._last_lowstate = time.monotonic_ns()
        stamp = self._header_stamp(msg)
        states = list(getattr(msg, "motor_state", []))
        joint = JointState()
        joint.header.stamp = stamp or self.get_clock().now().to_msg()
        joint.header.frame_id = "g1_base"
        if self.joint_names and len(self.joint_names) == len(states):
            joint.name = self.joint_names
        else:
            joint.name = ["joint_{:02d}".format(index) for index in range(len(states))]
        for state in states:
            joint.position.append(float(getattr(state, "q", 0.0)))
            joint.velocity.append(float(getattr(state, "dq", 0.0)))
            if hasattr(state, "tau_est"):
                joint.effort.append(float(state.tau_est))
            elif hasattr(state, "tau"):
                joint.effort.append(float(state.tau))
        self.joint_pub.publish(joint)
        self._health.received("joint_states")
        now_ns = self._last_lowstate
        if (not self._independent_imu_received
                or now_ns - self._last_imu > self.imu_fallback_timeout_ns):
            source = getattr(msg, "imu_state", None)
            if source is not None:
                self.imu_pub.publish(self._imu_message(source, stamp))
                self._health.received("imu")
                self._imu_source = self.lowstate_topic
        self._status_details.update(
            source_topic=self.lowstate_topic,
            motors=len(states),
            motor_temperatures_raw=[getattr(state, "temperature", None) for state in states],
            motor_voltages_raw=[getattr(state, "vol", None) for state in states],
            motor_status=[getattr(state, "motorstate", None) for state in states],
            mode_machine=getattr(msg, "mode_machine", None),
            mode_pr=getattr(msg, "mode_pr", None),
            tick=getattr(msg, "tick", None),
            imu_temperature_raw=getattr(getattr(msg, "imu_state", None), "temperature", None),
        )
        self._update_status()

    def _update_status(self) -> None:
        message, unavailable, health = self._health.snapshot()
        details = dict(self._status_details, **health)
        details["imu_source_topic"] = self._imu_source
        if self._message_error:
            self.status.set(self._message_error, DiagnosticStatus.ERROR, status_values(**details))
        else:
            self.status.set(message, DiagnosticStatus.WARN if unavailable else DiagnosticStatus.OK,
                            status_values(**details))

    def _publish_status(self) -> None:
        self._update_status()
        self.status.publish()


def main(args=None) -> None:
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--config", default=None)
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = G1Node(parsed.config)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
