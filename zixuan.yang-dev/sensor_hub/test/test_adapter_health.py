"""Adapter health distinguishes stale streams without ROS nodes or hardware."""
import json
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import pytest

from sensor_hub import stream_health
from sensor_hub.stream_health import StreamHealth


@pytest.fixture
def clock(monkeypatch):
    clock = SimpleNamespace(seconds=100.0)
    monkeypatch.setattr(stream_health, "time", SimpleNamespace(monotonic=lambda: clock.seconds))
    return clock


def test_stream_receipt_health_reports_missing_stale_and_recovery(clock):
    health = StreamHealth(("points", "imu"), 2.0)
    assert health.snapshot()[2]["waiting_streams"] == ["points", "imu"]
    health.received("points")
    health.received("imu")
    assert health.snapshot()[1] == []
    clock.seconds += 2.1
    health.received("imu")
    assert health.snapshot()[2]["stale_streams"] == ["points"]
    assert health.snapshot()[2]["stream_ages_seconds"]["points"] == pytest.approx(2.1)
    health.received("points")
    assert health.snapshot()[1] == []


@pytest.mark.parametrize("timeout", [0, -1, float("nan"), float("inf")])
def test_invalid_receipt_timeout_is_rejected(timeout):
    with pytest.raises(ValueError):
        StreamHealth(("one",), timeout)


def attach_methods(node, cls, names):
    for name in names:
        setattr(node, name, MethodType(getattr(cls, name), node))


def status_values(node):
    return node.status.set.call_args[0][2]


def test_livox_imu_does_not_mask_stale_points_and_recovers(clock):
    pytest.importorskip("rclpy")
    from diagnostic_msgs.msg import DiagnosticStatus
    from sensor_msgs.msg import Imu, PointCloud2
    from sensor_hub.livox_node import LivoxNode

    node = SimpleNamespace(
        _health=StreamHealth(("points", "imu"), 2.0), _points_count=0, _imu_count=0,
        _points_frame_id="", _points_size=0, points_pub=SimpleNamespace(publish=Mock()),
        imu_pub=SimpleNamespace(publish=Mock()), status=SimpleNamespace(set=Mock(), publish=Mock()))
    attach_methods(node, LivoxNode, ("_points_callback", "_imu_callback", "_update_status", "_publish_status"))
    node._points_callback(PointCloud2())
    node._imu_callback(Imu())
    assert node.status.set.call_args[0][1] == DiagnosticStatus.OK
    clock.seconds += 2.1
    node._imu_callback(Imu())
    node._publish_status()
    assert node.status.set.call_args[0][1] == DiagnosticStatus.WARN
    assert json.loads(status_values(node)["stale_streams"]) == ["points"]
    node._points_callback(PointCloud2())
    assert node.status.set.call_args[0][1] == DiagnosticStatus.OK
    clock.seconds += 2.1
    node._publish_status()
    assert json.loads(status_values(node)["stale_streams"]) == ["points", "imu"]


def test_g1_fallback_stays_healthy_but_missing_joint_stream_is_reported(clock, monkeypatch):
    pytest.importorskip("rclpy")
    from builtin_interfaces.msg import Time
    from diagnostic_msgs.msg import DiagnosticStatus
    from sensor_hub import g1_node as g1_module
    from sensor_hub.g1_node import G1Node

    monkeypatch.setattr(g1_module, "time", SimpleNamespace(monotonic_ns=lambda: int(clock.seconds * 1e9)))
    published = []
    node = SimpleNamespace(
        _health=StreamHealth(("joint_states", "imu"), 2.0), _status_details={}, _imu_source="", _message_error=None,
        _independent_imu_received=False, _last_lowstate=0, _last_imu=0,
        imu_fallback_timeout_ns=1_000_000_000, joint_names=[], family="hg",
        lowstate_topic="/lowstate", imu_topic="/secondary_imu",
        imu_pub=SimpleNamespace(publish=published.append), joint_pub=SimpleNamespace(publish=Mock()),
        status=SimpleNamespace(set=Mock(), publish=Mock()),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=123))))
    attach_methods(node, G1Node, ("_header_stamp", "_imu_message", "_imu_callback", "_lowstate_callback", "_update_status", "_publish_status"))
    imu = SimpleNamespace(quaternion=[1.0, 0.0, 0.0, 0.0], gyroscope=[0.0]*3, accelerometer=[0.0]*3)
    low = SimpleNamespace(motor_state=[], imu_state=imu)
    node._lowstate_callback(low)
    assert node.status.set.call_args[0][1] == DiagnosticStatus.OK
    assert status_values(node)["imu_source_topic"] == "/lowstate"
    node._imu_callback(imu)
    assert status_values(node)["imu_source_topic"] == "/secondary_imu"
    before = len(published)
    clock.seconds += 0.5
    node._lowstate_callback(low)
    assert len(published) == before
    clock.seconds += 0.6
    node._lowstate_callback(low)
    assert len(published) == before + 1
    assert status_values(node)["imu_source_topic"] == "/lowstate"
    assert node.status.set.call_args[0][1] == DiagnosticStatus.OK
    clock.seconds += 2.1
    node._imu_callback(imu)
    node._publish_status()
    assert json.loads(status_values(node)["stale_streams"]) == ["joint_states"]
    assert node.status.set.call_args[0][1] == DiagnosticStatus.WARN
    node._lowstate_callback(low)
    assert node.status.set.call_args[0][1] == DiagnosticStatus.OK


def test_odometry_status_expires_and_keeps_invalid_timestamp_warning(clock):
    pytest.importorskip("rclpy")
    from diagnostic_msgs.msg import DiagnosticStatus
    from nav_msgs.msg import Odometry
    from sensor_hub.odometry_node import OdometryNode

    node = SimpleNamespace(
        _health=StreamHealth(("odometry",), 2.0), _last_stamp=None, _last_timestamp_valid=False,
        _last_frame_id="", _last_received_stamp=None, _count=0, source_topic="/dog_odom",
        pub=SimpleNamespace(publish=Mock()), status=SimpleNamespace(set=Mock(), publish=Mock()))
    attach_methods(node, OdometryNode, ("_publish", "_update_status", "_publish_status"))
    message = Odometry()
    message.header.stamp.sec = 10
    node._publish(message)
    assert node.status.set.call_args[0][1] == DiagnosticStatus.OK
    clock.seconds += 2.1
    node._publish_status()
    assert node.status.set.call_args[0][1] == DiagnosticStatus.WARN
    assert json.loads(status_values(node)["stale_streams"]) == ["odometry"]
    message.header.stamp.sec = 11
    node._publish(message)
    assert node.status.set.call_args[0][1] == DiagnosticStatus.OK
    message.header.stamp.sec = 1
    node._publish(message)
    node._publish_status()
    assert node.status.set.call_args[0][0] == "invalid timestamp"
    assert node.status.set.call_args[0][1] == DiagnosticStatus.WARN
