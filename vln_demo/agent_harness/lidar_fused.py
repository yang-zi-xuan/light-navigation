"""ESDF pictures and lossless model views with current obstacle projections.

This module only decodes messages and draws a frozen pair of observations. It
does not subscribe, accumulate obstacles, select a path, or judge freshness.
An ESDF shade is a clipped distance, not an occupancy probability or evidence
that the ground has been observed free. Python 3.8 is supported.
"""
import base64
import io
import math
import numbers
import struct

from PIL import Image

from .lidar_grid import InvalidGrid, read_grid, robot_pixel
from .lidar_robot_marker import draw_robot_marker
from .lidar_viewport import adaptive_view


ESDF_TOPIC = "/esdf_map"
OBSTACLES_TOPIC = "/dynamic_obstacles"
OBSTACLE_RGB = (230, 81, 0)
MAX_OBSTACLE_POINTS = 500000
MAX_OBSTACLE_BYTES = 64 * 1024 * 1024
MAX_POINT_STEP = 1024
SELECTION_GUIDANCE = (
    "结合视觉细节、雷达广视角和远距离信息、手机导航规划终点与必要中间点，依据充分时尽量做长距离规划。"
    "相机视角有限，手机指引受定位与时效影响；雷达受环境与硬件影响，近处可能有较大噪声。"
    "地图外选点用有依据的 map 绝对 x/y，像素须在本帧内。"
    "亮色或缺少障碍不证明可通行；遵守底层避障、急停和停止约束。"
)


class InvalidFusedMap(ValueError):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


def _integer(value, minimum=0):
    return (isinstance(value, numbers.Integral) and not isinstance(value, bool)
            and value >= minimum)


def read_esdf(message):
    """Freeze the complete /esdf_map message, preserving its source geometry."""
    try:
        grid = read_grid(message)
    except InvalidGrid as exc:
        raise InvalidFusedMap(exc.code.replace("grid", "esdf")) from exc
    # The producer maps distances [0, 1] m to values [91, 1]. A -1 value
    # remains unknown; other OccupancyGrid encodings must not be guessed.
    invalid = bytes(0 if value == 0 or 2 <= value <= 92 else 1 for value in range(256))
    if b"\x01" in grid["cells"].translate(invalid):
        raise InvalidFusedMap("invalid_esdf_encoding")
    grid.update(frame_id="map", source_topic=ESDF_TOPIC,
                encoding="distance_0_to_1m_as_91_to_1")
    return grid


def read_obstacles(message):
    """Freeze finite map-frame XY points from a bounded PointCloud2 message.

    FLOAT32/FLOAT64 fields, big endian buffers, field padding, and organized
    clouds with padded rows are supported. An empty message is an observation
    of an empty overlay, not a request to retain the previous point cloud.
    """
    try:
        if message.header.frame_id != "map":
            raise InvalidFusedMap("unsupported_obstacles_frame")
        stamp = message.header.stamp
        if (not _integer(stamp.sec) or not _integer(stamp.nanosec)
                or stamp.nanosec >= 1000000000 or stamp.sec * 1000000000 + stamp.nanosec <= 0):
            raise InvalidFusedMap("invalid_obstacles_stamp")
        stamp_ns = int(stamp.sec) * 1000000000 + int(stamp.nanosec)
        width, height = message.width, message.height
        point_step, row_step = message.point_step, message.row_step
        if (not all(_integer(v) for v in (width, height, point_step, row_step))
                or width * height > MAX_OBSTACLE_POINTS
                or width > MAX_OBSTACLE_POINTS or height > MAX_OBSTACLE_POINTS
                or point_step > MAX_POINT_STEP):
            raise InvalidFusedMap("invalid_obstacles_dimensions")
        width, height, point_step, row_step = map(int, (width, height, point_step, row_step))
        if (row_step < width * point_step or row_step * height > MAX_OBSTACLE_BYTES
                or len(message.data) != row_step * height):
            raise InvalidFusedMap("invalid_obstacles_data_length")
        result = {"stamp_ns": stamp_ns, "frame_id": "map", "source_topic": OBSTACLES_TOPIC,
                  "point_count": width * height, "nonfinite_points": 0, "points": ()}
        if not width * height:
            # An explicit empty cloud may have the default (empty) field layout.
            if len(message.data):
                raise InvalidFusedMap("invalid_obstacles_data_length")
            return result
        if point_step <= 0 or not isinstance(message.is_bigendian, bool):
            raise InvalidFusedMap("invalid_obstacles_layout")
        fields = list(message.fields)
        if len(fields) > 64:
            raise InvalidFusedMap("invalid_obstacles_fields")
        layouts = {}
        for name in ("x", "y"):
            matching = [field for field in fields if field.name == name]
            if len(matching) != 1:
                raise InvalidFusedMap("invalid_obstacles_fields")
            field = matching[0]
            if (not _integer(field.datatype) or field.datatype not in (7, 8)
                    or not _integer(field.count) or field.count != 1
                    or not _integer(field.offset)):
                raise InvalidFusedMap("invalid_obstacles_fields")
            size = 4 if field.datatype == 7 else 8
            if field.offset + size > point_step:
                raise InvalidFusedMap("invalid_obstacles_fields")
            layouts[name] = (int(field.offset), size, "f" if size == 4 else "d")
        x_offset, x_size, x_type = layouts["x"]
        y_offset, y_size, y_type = layouts["y"]
        if max(x_offset, y_offset) < min(x_offset + x_size, y_offset + y_size):
            raise InvalidFusedMap("overlapping_obstacles_fields")
        # Copy once so a publisher/test mutating a source buffer cannot change
        # the observation while it is decoded or rendered later.
        data = bytes(message.data)
        endian = ">" if message.is_bigendian else "<"
        decode_x, decode_y = struct.Struct(endian + x_type), struct.Struct(endian + y_type)
        points, nonfinite = [], 0
        for row in range(height):
            base = row * row_step
            for column in range(width):
                offset = base + column * point_step
                x = decode_x.unpack_from(data, offset + x_offset)[0]
                y = decode_y.unpack_from(data, offset + y_offset)[0]
                if math.isfinite(x) and math.isfinite(y):
                    points.append((x, y))
                else:
                    nonfinite += 1
        result.update(points=tuple(points), nonfinite_points=nonfinite)
        return result
    except InvalidFusedMap:
        raise
    except (AttributeError, TypeError, ValueError, OverflowError, struct.error) as exc:
        raise InvalidFusedMap("invalid_obstacles_message") from exc


def _fused_layers(grid, obstacles):
    """Render complete, unmarked source layers before choosing a display crop."""
    width, height, resolution = grid["width"], grid["height"], grid["resolution_m"]
    # read_grid shifts all original values by one. Map -1 to gray, 1 to white
    # (distance >= 1 m), and 91 to black (zero obstacle distance).
    shades = [127] + [0] * 255
    for value in range(1, 92):
        shades[value + 1] = round(255 * (91 - value) / 90)
    grayscale = grid["cells"].translate(bytes(shades))
    rows = b"".join(grayscale[row * width:(row + 1) * width]
                    for row in range(height - 1, -1, -1))
    image = Image.frombytes("L", (width, height), rows).convert("RGB")
    pixels = image.load()
    origin_x, origin_y = grid["origin"]["x"], grid["origin"]["y"]
    bounds = grid["bounds_m"]
    outside = 0
    occupied_cells = set()
    for x, y in obstacles["points"]:
        if not (bounds["xmin"] <= x < bounds["xmax"] and bounds["ymin"] <= y < bounds["ymax"]):
            outside += 1
            continue
        column = int(math.floor((x - origin_x) / resolution))
        row = int(math.floor((y - origin_y) / resolution))
        # Floating point division at a far edge may round up by one cell.
        if not (0 <= column < width and 0 <= row < height):
            outside += 1
            continue
        occupied_cells.add((column, height - 1 - row))
    for cell in occupied_cells:
        pixels[cell] = OBSTACLE_RGB
    geometry = {
        "xmin": origin_x + .5 * resolution,
        "xmax": origin_x + (width - .5) * resolution,
        "ymin": origin_y + .5 * resolution,
        "ymax": origin_y + (height - .5) * resolution,
        "plot_rect": [0, 0, width - 1, height - 1],
        "width": width, "height": height, "pixels_per_metre": 1.0 / resolution,
        "x_right": True, "y_up": True, "view_shape": "rectangle",
        "pixel_reference": "cell_center", "resolution_m": resolution,
        "grid_bounds_m": dict(bounds), "grid_origin": dict(grid["origin"]),
        "source_grid_topic": ESDF_TOPIC, "source_grid_stamp_ns": grid["stamp_ns"],
        "source_topics": [ESDF_TOPIC, OBSTACLES_TOPIC],
        "source_esdf_stamp_ns": grid["stamp_ns"],
        "source_obstacles_stamp_ns": obstacles["stamp_ns"],
        "crop_applied": False, "resampling_applied": False,
        "obstacles_input_points": obstacles["point_count"],
        "obstacles_nonfinite_points": obstacles["nonfinite_points"],
        "obstacles_outside_grid": outside, "obstacles_drawn_cells": len(occupied_cells),
        "legend": {"esdf": "black=0 m; white>=1 m obstacle distance; gray=unknown (-1)",
                   "obstacles": "orange #e65100=current obstacle projection; one cell per pixel",
                   "warning": "ESDF brightness is not observed-free evidence; overlay is not motion classification",
                   "selection_guidance": SELECTION_GUIDANCE},
        "esdf_encoding": "distance_0_to_1m_as_91_to_1",
        "layers_synchronized": False,
    }
    return image, geometry


def _mark_robot(image, geometry, pose, pose_stamp_ns):
    geometry["robot_pixel"] = robot_pixel(pose, geometry)
    geometry["robot_marker"] = draw_robot_marker(image, pose, geometry, pose_stamp_ns)
    geometry["legend"]["robot"] = (
        "small hollow blue ring (ROBOT)=observed robot position; thin arrow=map yaw; "
        "no map text label; display overlay, not an obstacle; "
        "pose_stamp_ns is independent of map-layer timestamps"
    )
    return image, geometry


def _encode(image):
    output = io.BytesIO()
    image.save(output, format="PNG")
    return base64.b64encode(output.getvalue()).decode("ascii")


def fused_picture(grid, obstacles, *, pose=None, pose_stamp_ns=None):
    """Return the complete source picture and its unmodified map geometry."""
    image, geometry = _fused_layers(grid, obstacles)
    _mark_robot(image, geometry, pose, pose_stamp_ns)
    return _encode(image), geometry


def fused_observation(grid, obstacles, *, pose=None, pose_stamp_ns=None):
    """Return a compact model PNG and a complete source PNG from one snapshot.

    No interpolation is used. Crop selection sees only the original layers,
    then both pictures receive their own correctly projected robot marker.
    """
    full_image, full_geometry = _fused_layers(grid, obstacles)
    image, geometry = adaptive_view(full_image, full_geometry, pose)
    _mark_robot(full_image, full_geometry, pose, pose_stamp_ns)
    _mark_robot(image, geometry, pose, pose_stamp_ns)
    full_encoded = _encode(full_image)
    encoded = _encode(image) if geometry["crop_applied"] else full_encoded
    return encoded, geometry, full_encoded, full_geometry
