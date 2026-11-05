# 显示转换校验：点云布局、采样完整性、地图原始编码和预算。
import base64
import json
import struct

import pytest
from geometry_msgs.msg import Point32, Pose, PoseArray, PolygonStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CompressedImage, Image, LaserScan, PointCloud2, PointField, Range
from g1_console.configuration import BUDGET_DEFAULTS
from g1_console.display import display_json, point_cloud_json


# 构造 2×2 大端点云，每行追加 4 字节 padding，x 字段位于点内偏移 4。
def cloud_fixture():
    msg = PointCloud2(height=2, width=2, point_step=16, row_step=36, is_bigendian=True)
    msg.fields = [PointField(name="x", offset=4, datatype=PointField.FLOAT32, count=1)]
    msg.data = b"".join(struct.pack(">ffff", 0, i, 0, 0) for i in (1, 2)) + b"PAD!"
    msg.data = (
        bytes(msg.data) + b"".join(struct.pack(">ffff", 0, i, 0, 0) for i in (3, 4)) + b"PAD!"
    )
    return msg


# 在无需抽样时比较原始字节、行跨度和字段偏移，确认序列化没有改写布局。
def test_point_cloud_preserves_padding_and_endian():
    msg = cloud_fixture()
    result, sampled = point_cloud_json(msg, 10, 1024)
    assert base64.b64decode(result["data"]) == bytes(msg.data)
    assert result["is_bigendian"] and result["row_step"] == 36
    assert result["fields"][0]["offset"] == 4 and sampled == 0


# 将四点压到两点，检查输出单行及 x=1、3，验证抽样跨行时跳过 padding。
def test_sampling_uses_row_step_and_preserves_point_bytes():
    msg = cloud_fixture()
    result, sampled = point_cloud_json(msg, 2, 1024)
    raw = base64.b64decode(result["data"])
    assert result["width"] == 2 and result["height"] == 1 and sampled == 2
    assert struct.unpack_from(">f", raw, 4)[0] == 1
    assert struct.unpack_from(">f", raw, 20)[0] == 3


# 将 row_step 改得小于一行点数据，确认转换在读取字节前报告布局错误。
def test_invalid_cloud_layout_rejected():
    msg = cloud_fixture()
    msg.row_step = 20
    with pytest.raises(ValueError, match="row_step"):
        point_cloud_json(msg, 10, 1024)


# 确认地图的 0/-1 数据原样传给浏览器，由图层编码决定显示语义。
def test_grid_encoding_is_preserved():
    msg = OccupancyGrid()
    msg.info.width, msg.info.height = 2, 1
    msg.data = [0, -1]
    result, _ = display_json(msg, "nav_msgs/msg/OccupancyGrid", BUDGET_DEFAULTS)
    assert result["data"] == [0, -1]


# 分别制造栅格长度不符和格数超限，确认两种输入都不能序列化为正常地图。
def test_grid_length_and_budget_rejected():
    msg = OccupancyGrid()
    msg.info.width, msg.info.height = 2, 1
    msg.data = [0]
    with pytest.raises(ValueError, match="length"):
        display_json(msg, "nav_msgs/msg/OccupancyGrid", BUDGET_DEFAULTS)
    with pytest.raises(ValueError, match="budget"):
        display_json(msg, "nav_msgs/msg/OccupancyGrid", {**BUDGET_DEFAULTS, "max_map_cells": 1})


# LaserScan 中的 inf 与 NaN 转为 null，数组长度不变，整条消息可按严格 JSON 序列化。
def test_laser_scan_nonfinite_ranges_become_null_without_changing_length():
    msg = LaserScan(angle_min=-1.0, angle_increment=0.5, range_min=0.1, range_max=5.0)
    msg.ranges = [1.0, float("inf"), float("nan"), 2.0]
    result, _ = display_json(msg, "sensor_msgs/msg/LaserScan", BUDGET_DEFAULTS)
    assert result["ranges"] == [1.0, None, None, 2.0]
    assert json.dumps(result, allow_nan=False)


# 扫描点数超预算与角度增量为零分别给出明确原因。
def test_laser_scan_budget_and_zero_increment_rejected():
    msg = LaserScan(angle_increment=0.1)
    msg.ranges = [1.0] * 4
    with pytest.raises(ValueError, match="budget"):
        display_json(msg, "sensor_msgs/msg/LaserScan", {**BUDGET_DEFAULTS, "max_points": 3})
    msg.angle_increment = 0.0
    with pytest.raises(ValueError, match="angle_increment"):
        display_json(msg, "sensor_msgs/msg/LaserScan", BUDGET_DEFAULTS)


# Image 保留编码和行跨度，像素字节原样 base64；布局不足或超字节预算时拒绝。
def test_image_preserves_layout_and_rejects_short_or_large_data():
    msg = Image(height=2, width=2, encoding="rgb8", step=6)
    msg.data = bytes(range(12))
    result, _ = display_json(msg, "sensor_msgs/msg/Image", BUDGET_DEFAULTS)
    assert result["encoding"] == "rgb8" and result["step"] == 6
    assert base64.b64decode(result["data"]) == bytes(range(12))
    msg.data = bytes(range(8))
    with pytest.raises(ValueError, match="shorter"):
        display_json(msg, "sensor_msgs/msg/Image", BUDGET_DEFAULTS)
    msg.data = bytes(range(12))
    with pytest.raises(ValueError, match="budget"):
        display_json(msg, "sensor_msgs/msg/Image", {**BUDGET_DEFAULTS, "max_message_bytes": 8})


# CompressedImage 保留 format 字段；空数据明确报错。
def test_compressed_image_passthrough_and_empty_rejected():
    msg = CompressedImage(format="rgb8; jpeg compressed")
    msg.data = b"\xff\xd8\xff"
    result, _ = display_json(msg, "sensor_msgs/msg/CompressedImage", BUDGET_DEFAULTS)
    assert result["format"].endswith("jpeg compressed")
    assert base64.b64decode(result["data"]) == b"\xff\xd8\xff"
    msg.data = b""
    with pytest.raises(ValueError, match="no data"):
        display_json(msg, "sensor_msgs/msg/CompressedImage", BUDGET_DEFAULTS)


# Range 的 inf 与 PoseArray、Polygon 的数量预算受检查。
def test_range_sanitized_and_array_budgets_enforced():
    rng = Range(min_range=0.1, max_range=float("inf"), range=1.0)
    result, _ = display_json(rng, "sensor_msgs/msg/Range", BUDGET_DEFAULTS)
    assert result["max_range"] is None and result["range"] == 1.0
    poses = PoseArray(poses=[Pose(), Pose(), Pose()])
    with pytest.raises(ValueError, match="pose budget"):
        display_json(poses, "geometry_msgs/msg/PoseArray", {**BUDGET_DEFAULTS, "max_points": 2})
    polygon = PolygonStamped()
    polygon.polygon.points = [Point32(), Point32(), Point32()]
    with pytest.raises(ValueError, match="vertex budget"):
        display_json(
            polygon, "geometry_msgs/msg/PolygonStamped", {**BUDGET_DEFAULTS, "max_points": 2}
        )
