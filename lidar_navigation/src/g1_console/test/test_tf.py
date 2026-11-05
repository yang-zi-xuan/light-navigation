# 缺失 TF 必须报告错误；迟到 TF 重试保留原数据接收时刻。
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String
from tf2_ros import TransformException
from g1_console.configuration import BUDGET_DEFAULTS
from g1_console.ros_gateway import DisplayGateway


def test_string_status_needs_no_tf_but_path_still_reports_missing_tf():
    import time

    rclpy.init()
    node = DisplayGateway({"fixed_frame": "map", "layers": [], "budgets": BUDGET_DEFAULTS})
    try:
        status_layer = {"id": "status", "topic": "/status", "type": "std_msgs/msg/String"}
        node.convert_regular(status_layer, String(data='{"mode":"tracking"}'), time.monotonic())
        status = node.displays()[0]
        assert status["error"] is None
        assert status["message"]["data"] == '{"mode":"tracking"}'
        assert status["transform"] is None

        path_layer = {"id": "path", "topic": "/path", "type": "nav_msgs/msg/Path"}
        node.convert_regular(path_layer, Path(), time.monotonic())
        path = {item["layer_id"]: item for item in node.displays()}["path"]
        assert path["message"] is None
        assert path["error"] == "message frame_id is empty"
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


# 选定的 TF 帧从真实静态缓存取得；缺失帧单独报告，固定帧自身具有单位变换。
def test_selected_tf_frames_include_static_chain_and_preserve_parent():
    from geometry_msgs.msg import TransformStamped

    rclpy.init()
    node = DisplayGateway({"fixed_frame": "map", "layers": [], "budgets": BUDGET_DEFAULTS})
    try:
        for parent, child, x in (("map", "base_link", 2.0), ("base_link", "livox_frame", 0.3)):
            tf = TransformStamped()
            tf.header.frame_id = parent
            tf.child_frame_id = child
            tf.transform.rotation.w = 1.0
            tf.transform.translation.x = x
            node.tf_buffer.set_transform_static(tf, "fixture")
        frames, warnings = node.selected_frame_transforms(["map", "livox_frame", "missing"], "map")
        assert [item["child_frame_id"] for item in frames] == ["map", "livox_frame"]
        assert frames[0]["transform"]["translation"]["x"] == 0
        assert frames[1]["transform"]["translation"]["x"] == pytest.approx(2.3)
        source = frames[1]["source_transform"]
        assert source["header"]["frame_id"] == "base_link"
        assert source["transform"]["translation"]["x"] == 0.3
        assert frames[1]["age_seconds"] is None
        assert len(warnings) == 1 and warnings[0].startswith("missing:")
        dynamic = TransformStamped()
        dynamic.header.frame_id = "map"
        dynamic.child_frame_id = "moving_base"
        from rclpy.duration import Duration

        dynamic.header.stamp = (node.get_clock().now() - Duration(seconds=6)).to_msg()
        dynamic.transform.rotation.w = 1.0
        node.tf_buffer.set_transform(dynamic, "fixture")
        static = TransformStamped()
        static.header.frame_id = "moving_base"
        static.child_frame_id = "static_sensor"
        static.transform.rotation.w = 1.0
        node.tf_buffer.set_transform_static(static, "fixture")
        frames, warnings = node.selected_frame_transforms(["static_sensor"], "map")
        assert not warnings
        assert frames[0]["age_seconds"] >= 6
        assert frames[0]["source_transform"]["header"]["frame_id"] == "moving_base"
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


# 独立 Axes 不需要 TF 树元数据，直接查询保留同一真实变换。
def test_axes_lookup_preserves_transform_without_exporting_the_parent_tree(monkeypatch):
    """独立坐标轴直接查询所选变换，不执行完整TF树的YAML导出和解析。"""
    from geometry_msgs.msg import TransformStamped
    from tf2_msgs.msg import TFMessage
    import time

    rclpy.init()
    node = DisplayGateway({"fixed_frame": "map", "layers": [], "budgets": BUDGET_DEFAULTS})
    try:
        transform = TransformStamped()
        transform.header.frame_id = "map"
        transform.child_frame_id = "base_link"
        transform.transform.rotation.w = 1.0
        transform.transform.translation.x = 2.5
        node.tf_buffer.set_transform_static(transform, "fixture")

        def unexpected_tree_export():
            pytest.fail("independent Axes must not export the parent tree")

        monkeypatch.setattr(node, "tf_tree", unexpected_tree_export)
        layer = {
            "id": "axes",
            "topic": "/tf",
            "type": "tf2_msgs/msg/TFMessage",
            "style": {"tf_frames": ["base_link"], "tf_display_mode": "axes"},
        }
        node.convert_regular(layer, TFMessage(transforms=[transform]), time.monotonic())
        output = node.displays()[0]
        assert output["error"] is None
        frame = output["frame_transforms"][0]
        assert frame["transform"]["translation"]["x"] == 2.5
        assert frame["age_seconds"] is None
        assert "source_transform" not in frame
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


# 未知源 frame 必须抛 TF 异常，只有源 frame 已等于 map 才返回单位变换。
def test_unknown_frame_never_receives_identity_transform():
    rclpy.init()
    node = DisplayGateway({"fixed_frame": "map", "layers": [], "budgets": BUDGET_DEFAULTS})
    try:
        pose = PoseStamped()
        pose.header.frame_id = "missing_sensor"
        with pytest.raises(TransformException):
            node.transform(pose)
        pose.header.frame_id = "map"
        assert node.transform(pose)["rotation"]["w"] == 1
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


# 先收一条缺 TF 位姿，再补入匹配时间的变换，检查重试恢复且原接收时刻不变。
def test_single_latched_message_recovers_when_tf_arrives_later():
    import time
    from geometry_msgs.msg import TransformStamped

    rclpy.init()
    layer = {"id": "late", "topic": "/g1/test/late_pose", "type": "geometry_msgs/msg/PoseStamped"}
    node = DisplayGateway(
        {
            "fixed_frame": "map",
            "layers": [layer],
            "budgets": {**BUDGET_DEFAULTS, "tf_retry_seconds": 0.1},
        }
    )
    try:
        pose = PoseStamped()
        pose.header.frame_id = "late_sensor"
        pose.header.stamp = node.get_clock().now().to_msg()
        node.receive(layer, pose)
        deadline = time.monotonic() + 2
        while not node.displays() and time.monotonic() < deadline:
            time.sleep(0.02)
        first = node.displays()[0]
        assert first["error"]
        transform = TransformStamped()
        transform.header.frame_id = "map"
        transform.child_frame_id = "late_sensor"
        transform.header.stamp = pose.header.stamp
        transform.transform.translation.x = 2.0
        transform.transform.rotation.w = 1.0
        node.tf_buffer.set_transform(transform, "test")
        while time.monotonic() < deadline:
            current = node.displays()[0]
            if current["error"] is None:
                break
            time.sleep(0.02)
        assert current["error"] is None
        assert current["transform"]["translation"]["x"] == 2.0
        assert current["received_at"] == first["received_at"]
        assert current["age_seconds"] >= first["age_seconds"]
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
