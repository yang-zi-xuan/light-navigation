# Marker 增量通过真实显示网关聚合，DELETEALL 不依赖 frame。
import time
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import Marker
from g1_console.configuration import BUDGET_DEFAULTS
from g1_console.ros_gateway import DisplayGateway


# 模拟规划器在网页晚加入前发布的多条持久 Marker，整组不同 id 必须全部可见。
def test_late_join_preserves_multiple_transient_marker_updates():
    rclpy.init()
    publisher_node = rclpy.create_node("persistent_marker_source")
    publisher = publisher_node.create_publisher(
        Marker,
        "/g1/test/persistent_markers",
        QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    for identity in range(10):
        marker = Marker(id=identity, ns="waypoints")
        marker.header.frame_id = "map"
        marker.pose.orientation.w = 1.0
        publisher.publish(marker)
    layer = {
        "id": "persistent",
        "topic": "/g1/test/persistent_markers",
        "type": "visualization_msgs/msg/Marker",
        "durability": "transient_local",
    }
    node = DisplayGateway({"fixed_frame": "map", "layers": [layer], "budgets": BUDGET_DEFAULTS})
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        deadline = time.monotonic() + 5
        ids = set()
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            ready = node.displays()
            if ready and ready[0].get("message"):
                ids = {marker["id"] for marker in ready[0]["message"]["markers"]}
            if len(ids) == 10:
                break
        assert ids == set(range(10))
    finally:
        node.close()
        executor.shutdown()
        node.destroy_node()
        publisher_node.destroy_node()
        rclpy.shutdown()


# 通过显示工作线程合并两个 ADD 与一个 DELETE，随后验证无 frame 的 DELETEALL 生成空快照。
def test_incremental_messages_aggregate_and_deleteall_needs_no_frame():
    rclpy.init()
    layer = {"id": "markers", "topic": "/g1/test/markers", "type": "visualization_msgs/msg/Marker"}
    node = DisplayGateway({"fixed_frame": "map", "layers": [layer], "budgets": BUDGET_DEFAULTS})
    try:
        for identity in (1, 2):
            message = Marker(id=identity, ns="fixture")
            message.header.frame_id = "map"
            message.pose.orientation.w = 1.0
            node.receive(layer, message)
        node.receive(layer, Marker(id=1, ns="fixture", action=Marker.DELETE))
        deadline = time.monotonic() + 2
        while not node.displays() and time.monotonic() < deadline:
            time.sleep(0.02)
        data = node.displays()[0]
        assert data["error"] is None and data["snapshot"]
        assert [marker["id"] for marker in data["message"]["markers"]] == [2]
        previous = data["revision"]
        node.receive(layer, Marker(action=Marker.DELETEALL))
        while time.monotonic() < deadline:
            data = node.displays()[0]
            if data["revision"] > previous:
                break
            time.sleep(0.02)
        assert data["error"] is None and data["message"]["markers"] == []
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
