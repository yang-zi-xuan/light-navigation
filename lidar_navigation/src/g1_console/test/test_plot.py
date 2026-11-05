# 曲线数据通路校验：字段展平、拒绝规则、订阅持有与释放、样本游标。
import math
from pathlib import Path
import time

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, PointCloud2
from std_msgs.msg import Float64

from g1_console.configuration import load_profile
from g1_console.plot import PlotGateway, flatten_numeric, is_denied


# 里程计展平后保留位置、四元数和速度，协方差数组超过 16 项时整体跳过。
def test_flatten_odometry_keeps_scalars_and_skips_long_arrays():
    message = Odometry()
    message.pose.pose.position.x = 1.5
    message.twist.twist.angular.z = -0.25
    message.header.stamp.sec, message.header.stamp.nanosec = 12, 500_000_000
    fields, truncated = flatten_numeric(message)
    assert fields["pose.pose.position.x"] == 1.5
    assert fields["twist.twist.angular.z"] == -0.25
    assert fields["header.stamp"] == pytest.approx(12.5)
    assert not any("covariance" in name for name in fields)
    assert not truncated


# 四元数派生 roll、pitch、yaw；绕 z 轴转 90° 时 yaw 为 π/2，零四元数不派生。
def test_flatten_derives_euler_angles_from_quaternions():
    message = Odometry()
    message.pose.pose.orientation.z = math.sin(math.pi / 4)
    message.pose.pose.orientation.w = math.cos(math.pi / 4)
    fields, _ = flatten_numeric(message)
    assert fields["pose.pose.orientation.yaw"] == pytest.approx(math.pi / 2)
    assert fields["pose.pose.orientation.roll"] == pytest.approx(0.0, abs=1e-9)
    assert fields["pose.pose.orientation.pitch"] == pytest.approx(0.0, abs=1e-9)
    assert fields["pose.pose.orientation.z"] == pytest.approx(math.sin(math.pi / 4))
    # Quaternion.w 的消息默认值为 1，单位四元数照常派生；全零四元数不是有效姿态，不派生。
    identity, _ = flatten_numeric(Imu())
    assert identity["orientation.yaw"] == 0.0
    invalid = Imu()
    invalid.orientation.w = 0.0
    zero, _ = flatten_numeric(invalid)
    assert "orientation.yaw" not in zero


# 关节状态的数值数组按同级 name 数组标注，名称缺失的位置回退到数字下标。
def test_flatten_labels_arrays_with_joint_names():
    message = JointState(name=["FL_hip", ""], position=[0.1, 0.2], velocity=[1.0, 2.0])
    fields, _ = flatten_numeric(message)
    assert fields["position[FL_hip]"] == 0.1
    assert fields["position[1]"] == 0.2
    assert fields["velocity[FL_hip]"] == 1.0


# 非有限值不进入字段表，布尔量转为 0 或 1，较短数组按下标展开。
def test_flatten_drops_nonfinite_and_expands_short_arrays():
    message = Imu()
    message.angular_velocity.x = float("nan")
    message.angular_velocity.y = float("inf")
    message.linear_acceleration.z = 9.8
    message.orientation_covariance = [0.0] * 9
    fields, _ = flatten_numeric(message)
    assert "angular_velocity.x" not in fields and "angular_velocity.y" not in fields
    assert fields["linear_acceleration.z"] == 9.8
    assert fields["orientation_covariance[8]"] == 0.0


# 字段数超过上限时丢弃多余字段并报告截断。
def test_flatten_reports_truncation():
    fields, truncated = flatten_numeric(Odometry(), max_fields=5)
    assert len(fields) == 5 and truncated


# 点云、图像、地图和 Marker 类型通过图层显示，不允许进入曲线。
def test_large_message_types_are_denied():
    for name in (
        "livox_ros_driver2/msg/CustomMsg",
        "sensor_msgs/msg/PointCloud2",
        "sensor_msgs/msg/Image",
        "nav_msgs/msg/OccupancyGrid",
        "visualization_msgs/msg/MarkerArray",
    ):
        assert is_denied(name)
    assert not is_denied("sensor_msgs/msg/Imu")
    assert not is_denied("nav_msgs/msg/Path")


# 用真实 ROS 话题检查订阅创建、共享持有、样本游标、频率限制和释放销毁。
def test_gateway_subscription_lifecycle_and_cursors():
    profile = load_profile(Path(__file__).parents[1] / "config" / "observe.yaml")
    profile["budgets"]["max_plot_topics"] = 2
    profile["budgets"]["plot_max_hz"] = 20
    rclpy.init()
    gateway = PlotGateway(profile)
    probe = rclpy.create_node("plot_probe")
    value = probe.create_publisher(Float64, "/g1/test/value", 10)
    # 以下三个发布端只负责让话题出现在 ROS 图中。
    probe.create_publisher(PointCloud2, "/g1/test/cloud", 10)
    probe.create_publisher(Float64, "/g1/test/other", 10)
    probe.create_publisher(Float64, "/g1/test/third", 10)
    executor = SingleThreadedExecutor()
    executor.add_node(gateway)
    executor.add_node(probe)

    # 推进 executor，直到 Future 完成或超过期限。
    def settle(future, seconds=3.0):
        deadline = time.monotonic() + seconds
        while not future.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        return future

    try:
        # 先等待 ROS 图出现发布端，再提交订阅。
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline and not gateway.get_topic_names_and_types():
            executor.spin_once(timeout_sec=0.05)

        assert settle(gateway.subscribe("/g1/test/value", "page-a")).result()["type"] == (
            "std_msgs/msg/Float64"
        )
        # 同一话题的第二个页面共用一个订阅。
        settle(gateway.subscribe("/g1/test/value", "page-b")).result()
        assert len(gateway.topics) == 1

        # 非法名称、不存在的话题、拒绝类型分别给出明确原因。
        for topic, text in (
            ("g1/test/value", "absolute"),
            ("/g1/test/missing", "not present"),
            ("/g1/test/cloud", "layers"),
        ):
            with pytest.raises(ValueError, match=text):
                settle(gateway.subscribe(topic, "page-a")).result()

        # 达到话题数上限后拒绝新的话题，已有话题仍可被新页面持有。
        settle(gateway.subscribe("/g1/test/other", "page-a")).result()
        with pytest.raises(ValueError, match="limit"):
            settle(gateway.subscribe("/g1/test/third", "page-a")).result()

        # 以 100 Hz 发布 0.5 s，频率限制应把样本压到约 20 Hz 以内。
        deadline = time.monotonic() + 0.5
        sent = 0
        while time.monotonic() < deadline:
            msg = Float64()
            msg.data = float(sent)
            value.publish(msg)
            sent += 1
            executor.spin_once(timeout_sec=0.01)
        for _ in range(20):
            executor.spin_once(timeout_sec=0.02)

        cursors = {}
        first = gateway.drain("page-a", cursors)
        batch = next(item for item in first if item["topic"] == "/g1/test/value")
        assert batch["fields"] == ["data"]
        assert 1 <= len(batch["samples"]) <= 15
        values = [sample[1]["data"] for sample in batch["samples"]]
        assert values == sorted(values)
        # 游标推进后没有新样本时不再重复发送旧样本。
        again = [b for b in gateway.drain("page-a", cursors) if b["topic"] == "/g1/test/value"]
        assert not again or all(not b["samples"] for b in again)
        # 未持有话题的页面拿不到数据。
        assert gateway.drain("page-x", {}) == []

        # 页面 a 释放后页面 b 仍持有；两者都释放时订阅销毁。
        settle(gateway.unsubscribe("/g1/test/value", "page-a")).result()
        assert "/g1/test/value" in gateway.topics
        settle(gateway.unsubscribe("/g1/test/value", "page-b")).result()
        assert "/g1/test/value" not in gateway.topics

        # 页面断开时一次释放全部持有。
        settle(gateway.subscribe("/g1/test/value", "page-c")).result()
        future = gateway.enqueue("release", "", "page-c")
        settle(future)
        assert "/g1/test/value" not in gateway.topics
    finally:
        executor.shutdown()
        gateway.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


def test_cancelled_queued_future_cannot_kill_plot_executor_or_create_a_holder():
    from concurrent.futures import Future
    from queue import Queue
    from types import SimpleNamespace

    calls = []
    owner = SimpleNamespace(requests=Queue(), topics={},
                            add_holder=lambda topic, page: calls.append((topic, page)) or {"topic": topic})
    cancelled, next_request = Future(), Future()
    cancelled.cancel()
    owner.requests.put(("subscribe", "/cancelled", "page", cancelled))
    owner.requests.put(("subscribe", "/healthy", "other-page", next_request))
    PlotGateway.process_requests(owner)
    assert calls == [("/healthy", "other-page")]
    assert cancelled.cancelled()
    assert next_request.result() == {"topic": "/healthy"}
