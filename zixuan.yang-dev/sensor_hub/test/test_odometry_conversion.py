"""Custom Unitree odometry preserves the IMU's heading."""
import math
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from sensor_hub.odometry_node import OdometryNode


def test_unitree_heading_uses_wxyz_order_and_normalizes():
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=123))))
    source = SimpleNamespace(position=[1.0, 2.0, 3.0], velocity=[0.0, 0.0, 0.0],
                             imu_state=SimpleNamespace(quaternion=[2.0, 0.0, 0.0, 2.0]))
    output = OdometryNode._convert_generic(node, source)
    orientation = output.pose.pose.orientation
    assert orientation.w == pytest.approx(math.sqrt(0.5))
    assert orientation.z == pytest.approx(math.sqrt(0.5))
    assert orientation.x == orientation.y == 0.0
    assert output.pose.pose.position.x == 1.0
    assert output.pose.pose.position.y == 2.0


def test_standard_odometry_is_forwarded_unchanged():
    published = []
    node = SimpleNamespace(_publish=published.append)
    message = Odometry()
    message.header.frame_id = "existing_odom"
    message.child_frame_id = "existing_base"
    message.pose.pose.orientation.z = 0.5
    message.pose.covariance[0] = 3.0
    OdometryNode._callback(node, message)
    assert published[0] is message
    assert published[0].pose.covariance[0] == 3.0
