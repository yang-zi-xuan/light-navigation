# 隔离 ROS 显示联调与显式目标 Topic 发布校验。
from pathlib import Path
import time
import struct

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField
from rclpy.executors import SingleThreadedExecutor
from tf2_ros import StaticTransformBroadcaster
from g1_console.configuration import BUDGET_DEFAULTS, load_profile
from g1_console.ros_gateway import DisplayGateway


# 用定向测试发布端检查点云、栅格与真实 TF 订阅，不依赖产品中的场景生成器。
def test_ros_cloud_and_grid_reach_display_cache_with_real_tf():
    profile = {
        "fixed_frame": "map",
        "budgets": BUDGET_DEFAULTS,
        "layers": [
            {
                "id": "cloud",
                "topic": "/g1/test/registered_cloud",
                "type": "sensor_msgs/msg/PointCloud2",
                "fixed_frame": "map",
            },
            {
                "id": "grid",
                "topic": "/g1/test/occupancy",
                "type": "nav_msgs/msg/OccupancyGrid",
                "fixed_frame": "map",
            },
        ],
    }
    rclpy.init()
    probe, display = rclpy.create_node("display_probe"), DisplayGateway(profile)
    executor = SingleThreadedExecutor()
    executor.add_node(probe)
    executor.add_node(display)
    cloud_pub = probe.create_publisher(PointCloud2, "/g1/test/registered_cloud", 1)
    grid_pub = probe.create_publisher(OccupancyGrid, "/g1/test/occupancy", 1)
    broadcaster = StaticTransformBroadcaster(probe)
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = "map", "test_sensor"
    transform.transform.translation.x = 2.0
    transform.transform.rotation.w = 1.0
    broadcaster.sendTransform(transform)
    cloud = PointCloud2(height=1, width=1, point_step=12, row_step=12)
    cloud.header.frame_id = "test_sensor"
    cloud.fields = [
        PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
        for i, name in enumerate(("x", "y", "z"))
    ]
    cloud.data = struct.pack("<fff", 1.25, -2.5, 0.5)
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width, grid.info.height, grid.info.resolution = 2, 2, 0.1
    grid.info.origin.orientation.w = 1.0
    grid.data = [0, 100, -1, 0]
    try:
        deadline = time.monotonic() + 15
        ready = {}
        while time.monotonic() < deadline:
            cloud.header.stamp = grid.header.stamp = probe.get_clock().now().to_msg()
            cloud_pub.publish(cloud)
            grid_pub.publish(grid)
            executor.spin_once(timeout_sec=0.05)
            ready = {item["layer_id"]: item for item in display.displays()}
            # TF 通过 /tf_static 到达后，原始点云字节保持不变，变换单独进入信封。
            if len(ready) == len(profile["layers"]) and all(
                item["error"] is None for item in ready.values()
            ):
                break
        assert set(ready) == {layer["id"] for layer in profile["layers"]}
        errors = {name: item["error"] for name, item in ready.items() if item["error"]}
        assert not errors, errors
        assert ready["cloud"]["message"]["width"] == 1
        assert ready["cloud"]["transform"]["translation"]["x"] == pytest.approx(2.0)
        assert ready["grid"]["message"]["data"] == [0, 100, -1, 0]
        assert ready["grid"]["transform"]["rotation"]["w"] == 1
        assert ready["cloud"]["count"] > 0
        assert {item["frame"] for item in display.tf_tree()} >= {"test_sensor"}
    finally:
        display.close()
        executor.shutdown()
        display.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


# 在 observe 测试 profile 显式启用新目标 Topic，使用独立订阅者检查实际 frame 和位置。
def test_explicit_observe_goal_profile_publishes_only_configured_topic():
    from g1_console.ros_gateway import RosGateway

    profile = load_profile(Path(__file__).parents[1] / "config" / "observe.yaml")
    # The user's saved profile enables goals; this test explicitly selects its own isolated topic.
    profile["goals"].update(enabled=True, topic="/g1/test/configured_goal", frame="test_map")
    rclpy.init()
    gateway = RosGateway(profile)
    probe = rclpy.create_node("configured_goal_probe")
    received = []
    probe.create_subscription(PoseStamped, "/g1/test/configured_goal", received.append, 1)
    executor = SingleThreadedExecutor()
    executor.add_node(gateway)
    executor.add_node(probe)
    try:
        deadline = time.monotonic() + 5
        while not received and time.monotonic() < deadline:
            gateway.publish_goal(3.0, -1.0, 0.0, 0.4)
            executor.spin_once(timeout_sec=0.05)
        assert received
        assert received[-1].header.frame_id == "test_map"
        assert received[-1].pose.position.x == 3.0
        assert gateway.goal_pub.topic_name == "/g1/test/configured_goal"
    finally:
        executor.shutdown()
        gateway.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


# observe 配置的全部图层都能建立订阅；没有任何发布者时不产生信封，也不报错。
def test_observe_profile_creates_every_subscription_and_waits_without_publishers():
    profile = load_profile(Path(__file__).parents[1] / "config" / "observe.yaml")
    rclpy.init()
    display = DisplayGateway(profile)
    try:
        assert set(display.subscriptions_by_id) == {layer["id"] for layer in profile["layers"]}
        assert len(profile["layers"]) <= profile["budgets"]["max_layers"]
        time.sleep(0.3)
        assert display.displays() == []
        assert display.tf_tree() == []
    finally:
        display.close()
        display.destroy_node()
        rclpy.shutdown()
