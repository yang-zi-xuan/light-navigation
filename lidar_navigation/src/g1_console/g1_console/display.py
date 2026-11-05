# 显示序列化：保留原字段、端序和占据编码，仅对显示副本做有界抽样。
"""Bounded ROS display serialization. Display data never returns to navigation."""

import base64
import json
import math
import struct
import zlib
import numpy as np
from rosidl_runtime_py.convert import message_to_ordereddict

# 这些类型的浮点字段可能含 inf 或 NaN，序列化前统一替换为 null。
SANITIZED_TYPES = {
    "sensor_msgs/msg/Range",
    "geometry_msgs/msg/PoseArray",
    "geometry_msgs/msg/PointStamped",
    "geometry_msgs/msg/PoseWithCovarianceStamped",
    "geometry_msgs/msg/PolygonStamped",
}

LIVOX_TYPE = "livox_ros_driver2/msg/CustomMsg"
SDF_TYPE = "sdf_interfaces/msg/SdfMap"


def sdf_grid_json(message, budget):
    """Display the planner's committed SDF with the legacy 0..1 m gray scale.

    This is a web-only copy. The header, row-major cell order, origin and cell
    size retain the navigation input; no ROS map or planning state is changed.
    """
    width, height = message.map_size.x, message.map_size.y
    cells = width * height
    if width <= 0 or height <= 0 or cells > budget["max_map_cells"]:
        raise ValueError("SDF map dimensions exceed cell budget")
    if len(message.sdf) != cells:
        raise ValueError("SDF map data length does not match dimensions")
    if (not math.isfinite(message.scale) or message.scale <= 0 or
            not math.isfinite(message.origin.x) or not math.isfinite(message.origin.y)):
        raise ValueError("SDF map geometry is invalid")
    if cells * 4 > budget["max_message_bytes"]:
        raise ValueError("SDF map exceeds message byte budget")
    values = np.asarray(message.sdf, dtype=np.float64)
    # Match C++ round(91 - clamp(distance, 0, 1) * 90), including ties.
    mapped = np.floor(91.0 - np.clip(values, 0.0, 1.0) * 90.0 + 0.5)
    mapped[np.isnan(values) | np.isneginf(values)] = -1
    return {
        "header": message_to_ordereddict(message.header),
        "info": {
            "width": width, "height": height, "resolution": message.scale,
            "origin": {
                "position": {"x": message.origin.x, "y": message.origin.y, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
            },
        },
        "data": mapped.astype(np.int8).tolist(),
        "sdf_revision": int(message.revision),
    }


# 从有效 point_num 范围提取 Livox 原始点，只转换 Web 副本的布局，不发布新的 ROS 点云。
def livox_cloud_json(message, max_points, max_bytes, source_frame, binary=False):
    count = message.point_num
    if count < 0 or count > len(message.points):
        raise ValueError("Livox point_num exceeds points array")
    if len(message.points) * 20 > max_bytes:
        raise ValueError("Livox point array exceeds message byte budget")
    if not source_frame:
        raise ValueError("Livox source_frame must match the driver frame_id")
    stride = max(1, math.ceil(count / max_points))
    selected = range(0, count, stride)
    data = bytearray(len(selected) * 20)
    for index, offset in enumerate(selected):
        point = message.points[offset]
        struct.pack_into(
            "<fffBBBBI",
            data,
            index * 20,
            point.x,
            point.y,
            point.z,
            point.reflectivity,
            point.tag,
            point.line,
            0,
            point.offset_time,
        )
    # 标准 Header 优先保留实际 frame；无 frame 字段的兼容消息须显式配置来源。
    header = {"stamp": message_to_ordereddict(message.header.stamp), "frame_id": getattr(message.header, "frame_id", "") or source_frame}
    fields = [
        {"name": name, "offset": offset, "datatype": datatype, "count": 1}
        for name, offset, datatype in (
            ("x", 0, 7),
            ("y", 4, 7),
            ("z", 8, 7),
            ("intensity", 12, 2),
            ("reflectivity", 12, 2),
            ("tag", 13, 2),
            ("line", 14, 2),
            ("offset_time", 16, 6),
        )
    ]
    return {
        "header": header,
        "height": 1,
        "width": len(selected),
        "fields": fields,
        "is_bigendian": False,
        "point_step": 20,
        "row_step": len(data),
        "is_dense": False,
        "data": bytes(data) if binary else base64.b64encode(data).decode("ascii"),
        # uint64 纳秒以十进制字符串传输，避免浏览器 Number 丢失低位。
        "livox": {
            "timebase": str(message.timebase),
            "lidar_id": message.lidar_id,
            "point_num": count,
        },
    }, count - len(selected)


# 按 PointCloud2 行布局复制原字节；超预算时等间隔抽取完整点，返回 JSON 字段和丢弃点数。
def point_cloud_json(message, max_points, max_bytes, binary=False):
    count = message.width * message.height
    size = len(message.data)
    if size > max_bytes:
        raise ValueError("point cloud exceeds message byte budget")
    if message.point_step <= 0 or message.row_step < message.width * message.point_step:
        raise ValueError("invalid PointCloud2 point_step or row_step")
    if size < message.row_step * message.height:
        raise ValueError("PointCloud2 data is shorter than row layout")
    result = {
        "header": message_to_ordereddict(message.header),
        "height": message.height,
        "width": message.width,
        "fields": [message_to_ordereddict(field) for field in message.fields],
        "is_bigendian": message.is_bigendian,
        "point_step": message.point_step,
        "row_step": message.row_step,
        "is_dense": message.is_dense,
    }
    data = bytes(message.data)
    sampled = 0
    if count > max_points:
        # 向上取整计算抽样步长，确保点数不超过 max_points；行列索引跳过原行尾 padding。
        stride = math.ceil(count / max_points)
        indices = range(0, count, stride)
        data = b"".join(
            data[
                (i // message.width) * message.row_step
                + (i % message.width) * message.point_step : (i // message.width) * message.row_step
                + (i % message.width + 1) * message.point_step
            ]
            for i in indices
        )
        # 选中点拼成无行填充的单行；fields、point_step 与端序沿用原消息供浏览器解码。
        result.update(height=1, width=len(indices), row_step=len(indices) * message.point_step)
        sampled = count - len(indices)
    # base64 只改变传输编码，坐标值与原 frame 不在服务器中改写。
    result["data"] = data if binary else base64.b64encode(data).decode("ascii")
    return result, sampled


# 递归把非有限浮点替换为 None，使 allow_nan=False 的 JSON 序列化可以保留数组长度。
def finite_json(value):
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {key: finite_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_json(item) for item in value]
    return value


# 复制 LaserScan 的极坐标定义与有限化后的 ranges、intensities；点数超预算时拒绝显示。
def laser_scan_json(message, max_points):
    if len(message.ranges) > max_points:
        raise ValueError("scan exceeds point budget")
    if message.angle_increment == 0 and len(message.ranges) > 1:
        raise ValueError("scan angle_increment must be nonzero")
    result = message_to_ordereddict(message)
    result["ranges"] = [float(v) for v in message.ranges]
    result["intensities"] = [float(v) for v in message.intensities][: len(message.ranges)]
    return finite_json(result)


# 保留 Image 的编码、行跨度与尺寸，像素字节用 base64 传输；布局不足以覆盖全部行时拒绝显示。
def image_json(message, max_bytes):
    size = len(message.data)
    if size > max_bytes:
        raise ValueError("image exceeds message byte budget")
    if message.width <= 0 or message.height <= 0 or message.step <= 0:
        raise ValueError("image width, height and step must be positive")
    if size < message.step * message.height:
        raise ValueError("image data is shorter than step * height")
    return {
        "header": message_to_ordereddict(message.header),
        "height": message.height,
        "width": message.width,
        "encoding": message.encoding,
        "is_bigendian": message.is_bigendian,
        "step": message.step,
        "data": base64.b64encode(bytes(message.data)).decode("ascii"),
    }


# 复制 CompressedImage 的格式字符串和压缩字节，由浏览器按 jpeg 或 png 解码。
def compressed_image_json(message, max_bytes):
    if len(message.data) > max_bytes:
        raise ValueError("compressed image exceeds message byte budget")
    if not message.data:
        raise ValueError("compressed image has no data")
    return {
        "header": message_to_ordereddict(message.header),
        "format": message.format,
        "data": base64.b64encode(bytes(message.data)).decode("ascii"),
    }


def occupancy_grid_json(message, budget):
    """Large grids retain every signed cell in a compressed Web-only copy."""
    cells = message.info.width * message.info.height
    if message.info.width <= 0 or message.info.height <= 0 or cells > budget["max_map_cells"]:
        raise ValueError("map exceeds cell budget")
    if len(message.data) != cells:
        raise ValueError("map data length does not match dimensions")
    if cells <= 65536:
        return message_to_ordereddict(message)
    # Do not materialize millions of Python integers before compression.
    values = np.asarray(message.data, dtype=np.int8)
    return {
        "header": message_to_ordereddict(message.header),
        "info": message_to_ordereddict(message.info),
        "data_encoding": "zlib-int8-base64",
        "data": base64.b64encode(zlib.compress(values.tobytes(), level=1)).decode("ascii"),
    }


# 按消息类型检查点、格或坐标轴数量，生成 JSON 对象，再检查实际 UTF-8 序列化字节数。
def display_json(message, type_name, budget, source_frame=None, binary=False):
    sampled = 0
    if type_name == "nav_msgs/msg/OccupancyGrid":
        result = occupancy_grid_json(message, budget)
    elif type_name == SDF_TYPE:
        result = sdf_grid_json(message, budget)
    elif type_name == LIVOX_TYPE:
        result, sampled = livox_cloud_json(
            message, budget["max_points"], budget["max_message_bytes"], source_frame, binary
        )
    elif type_name == "sensor_msgs/msg/PointCloud2":
        result, sampled = point_cloud_json(
            message, budget["max_points"], budget["max_message_bytes"], binary
        )
    elif type_name == "sensor_msgs/msg/LaserScan":
        result = laser_scan_json(message, budget["max_points"])
    elif type_name == "sensor_msgs/msg/Image":
        result = image_json(message, budget["max_message_bytes"])
    elif type_name == "sensor_msgs/msg/CompressedImage":
        result = compressed_image_json(message, budget["max_message_bytes"])
    else:
        if type_name == 'plan_interfaces/msg/DynamicObstacleArray' and len(message.obstacles) > 128:
            raise ValueError('dynamic obstacles exceed display budget')
        if type_name in {"nav_msgs/msg/Path", "plan_interfaces/msg/Se2Path"} and len(message.poses) > budget["max_points"]:
            raise ValueError("path exceeds pose budget")
        if (
            type_name == "tf2_msgs/msg/TFMessage"
            and len(message.transforms) > budget["max_markers"]
        ):
            raise ValueError("TF message exceeds frame budget")
        if type_name == "nav_msgs/msg/OccupancyGrid":
            cells = message.info.width * message.info.height
            if cells > budget["max_map_cells"]:
                raise ValueError("map exceeds cell budget")
            if len(message.data) != cells:
                raise ValueError("map data length does not match dimensions")
        if type_name == "geometry_msgs/msg/PoseArray" and len(message.poses) > budget["max_points"]:
            raise ValueError("pose array exceeds pose budget")
        if (
            type_name == "geometry_msgs/msg/PolygonStamped"
            and len(message.polygon.points) > budget["max_points"]
        ):
            raise ValueError("polygon exceeds vertex budget")
        result = message_to_ordereddict(message)
        # Range、协方差等字段可能含 inf 或 NaN，清洗后保持字段与数组长度不变。
        if type_name in SANITIZED_TYPES:
            result = finite_json(result)
    # 原始输入和序列化负载都受字节预算约束。
    is_binary = isinstance(result.get("data"), bytes)
    binary_data = result["data"] if is_binary else b""
    metadata = (
        {key: value for key, value in result.items() if key != "data"} if is_binary else result
    )
    encoded = json.dumps(metadata, separators=(",", ":"), allow_nan=False)
    if len(encoded.encode("utf-8")) + len(binary_data) > budget["max_message_bytes"]:
        raise ValueError("serialized display exceeds byte budget")
    return result, sampled
