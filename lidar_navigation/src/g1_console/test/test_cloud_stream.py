"""逐帧队列、发送游标及消费确认回归，不依赖传感器或机器人动作。"""

from collections import deque
import threading
import time

import pytest
import rclpy
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import TransformStamped
from g1_console.cloud_stream import CloudFrames
from g1_console.configuration import BUDGET_DEFAULTS
from g1_console.ros_gateway import DisplayGateway
from g1_console.stream_flow import DisplayFlow, fair_displays, display_selection


def test_queue_bounds_bytes_and_frames_with_per_layer_loss_accounting():
    queue = CloudFrames(3, 10)
    queue.append("a", 1, 4)
    queue.append("b", 2, 4)
    queue.append("a", 3, 4)
    assert queue.dropped == {"a": 1}
    assert [value for _, value, _ in queue.frames] == [2, 3]
    waiting = queue.take()
    queue.append("a", 4, 1)
    queue.prepend(waiting)
    assert [value for _, value, _ in queue.frames] == [2, 3, 4]
    queue.append("b", 5, 1)
    assert queue.dropped == {"a": 1, "b": 1}


def test_small_client_window_rotates_layers_without_starving_clouds():
    frames = [
        {"layer_id": layer, "revision": revision}
        for layer, count in [("robot", 1), ("tf", 1), ("cloud", 4), ("hidden", 2)]
        for revision in range(1, count + 1)
    ]
    ordered = list(fair_displays(frames, {"robot", "tf", "cloud"}, "robot"))
    assert [frame["layer_id"] for frame in ordered[:3]] == ["tf", "cloud", "robot"]
    assert [frame["revision"] for frame in ordered if frame["layer_id"] == "cloud"] == [1, 2, 3, 4]


def test_display_selection_is_bounded_to_the_current_view_and_has_no_ros_write_fields():
    assert display_selection(
        {"kind": "display_layers", "layer_ids": ["cloud"]}, {"cloud", "robot"}
    ) == {"cloud"}
    assert not display_selection({"kind": "display_layers", "layer_ids": []}, {"cloud"})
    for layers in (["outside"], ["cloud", "cloud"], [1], "cloud"):
        with pytest.raises(ValueError):
            display_selection({"kind": "display_layers", "layer_ids": layers}, {"cloud"})


def test_slow_consumer_is_bounded_and_only_valid_acknowledgements_advance():
    flow = DisplayFlow(2, 0.75)
    assert flow.sent(1) == 1
    assert flow.sent(1.1) == 2
    assert flow.full and flow.expired(1.76)
    for message in (
        {"kind": "control", "sequence": 1},
        {"kind": "display_ack", "sequence": 3},
        {"kind": "display_ack", "sequence": True},
        {"kind": "display_ack", "sequence": 1, "topic": "/x"},
    ):
        with pytest.raises(ValueError):
            flow.acknowledge(message)
    flow.acknowledge({"kind": "display_ack", "sequence": 1})
    assert not flow.full and not flow.expired(1.76)
    flow.acknowledge({"kind": "display_ack", "sequence": 2})
    assert not flow.pending


def cloud(index, frame="map"):
    import struct

    message = PointCloud2(width=1, height=1, point_step=12, row_step=12)
    message.header.frame_id = frame
    message.fields = [
        PointField(name=name, offset=i * 4, datatype=7, count=1)
        for i, name in enumerate(("x", "y", "z"))
    ]
    message.data = struct.pack("<fff", index, 1.0, 2.0)
    return message


def wait_until(condition):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        if condition():
            return
        time.sleep(0.005)
    assert condition()


def test_every_cloud_is_converted_in_order_even_when_state_rate_is_one_hz():
    layer = {
        "id": "cloud",
        "topic": "/g1/test/native_cloud",
        "type": "sensor_msgs/msg/PointCloud2",
    }
    rclpy.init()
    node = DisplayGateway(
        {"fixed_frame": "map", "layers": [layer], "budgets": {**BUDGET_DEFAULTS, "display_hz": 1}}
    )
    try:
        node.receive(layer, cloud(0))
        wait_until(lambda: len(node.displays()) == 1)
        first = node.displays()[0]
        cursor = {"cloud": first["revision"]}
        for i in range(1, 51):
            node.receive(layer, cloud(i))
            time.sleep(0.002)
        wait_until(lambda: node.displays()[0]["converted_count"] == 51)
        frames = node.displays(cursor)
        assert [frame["source_sequence"] for frame in frames] == list(range(2, 52))
        assert all(
            frame["pending_dropped_frames"] == 0 and frame["error"] is None for frame in frames
        )
        # 不同客户端各自读取，不消费另一个客户端的发送历史。
        assert len(node.displays(cursor)) == 50
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


def test_clouds_wait_for_late_tf_without_overwriting_following_frames():
    layer = {
        "id": "cloud",
        "topic": "/g1/test/native_late_tf",
        "type": "sensor_msgs/msg/PointCloud2",
    }
    rclpy.init()
    node = DisplayGateway({"fixed_frame": "map", "layers": [layer], "budgets": BUDGET_DEFAULTS})
    try:
        for i in range(5):
            message = cloud(i, "late_cloud_sensor")
            node.receive(layer, message)
        time.sleep(0.03)
        assert not node.displays()
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = "map", "late_cloud_sensor"
        transform.transform.rotation.w = 1.0
        transform.transform.translation.x = 3.0
        node.tf_buffer.set_transform_static(transform, "test")
        wait_until(lambda: bool(node.displays()) and node.displays()[0]["converted_count"] == 5)
        frames = node.displays({"cloud": 0})
        assert [frame["source_sequence"] for frame in frames] == [1, 2, 3, 4, 5]
        assert all(frame["transform"]["translation"]["x"] == 3 for frame in frames)
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


def test_tf_wait_expiry_reports_the_missing_frame_instead_of_silently_dropping():
    layer = {"id": "cloud", "topic": "/g1/test/missing_tf", "type": "sensor_msgs/msg/PointCloud2"}
    rclpy.init()
    node = DisplayGateway({"fixed_frame": "map", "layers": [layer], "budgets": BUDGET_DEFAULTS})
    try:
        node.receive(layer, cloud(0, "missing_sensor"))
        wait_until(lambda: bool(node.displays()))
        result = node.displays()[0]
        assert "missing_sensor" in result["error"]
        assert result["age_seconds"] >= node.tf_grace
        assert result["pending_dropped_frames"] == 0
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
