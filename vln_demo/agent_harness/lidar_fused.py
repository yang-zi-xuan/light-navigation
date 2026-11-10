"""ESDF pictures and lossless model views with current obstacle projections.

This module only decodes messages and draws a frozen pair of observations. It
does not subscribe, accumulate obstacles, select a path, or judge freshness.
The ground is one solid colour: no brightness says anything about whether the
ground was observed or is free. A halo is a clipped distance to an obstacle,
and the dark wall outlines come from the ESDF and the local occupancy grid.
Python 3.8 is supported.
"""
import base64
import io
import math
import numbers
import struct

from PIL import Image, ImageChops, ImageFilter, ImageOps

from .lidar_grid import InvalidGrid, read_grid, robot_pixel
from .lidar_robot_marker import draw_robot_marker
from .lidar_viewport import adaptive_view
from .navigation_manual import section


ESDF_TOPIC = "/esdf_map"
OBSTACLES_TOPIC = "/dynamic_obstacles"
LOCAL_GRID_TOPIC = "/g1/navigation/local_grid"
GROUND_RGB = (255, 255, 255)
ESDF_UNKNOWN_RGB = (127, 127, 127)  # an ESDF cell marked -1; the producer does not emit it today
OBSTACLE_RGB = (230, 81, 0)  # every obstacle cell: ESDF 0 m, local-grid occupied, current cloud, and the joins
HALO_RANGE_M = 0.525  # distance shaded around obstacles; the ESDF saturates at 1 m
HALO_RGB = (70, 72, 78)
HALO_OPACITY = 255  # halo alpha (0-255) at the obstacle edge, fading to zero at HALO_RANGE_M
HALO_FALLOFF = 0.75  # exponent of the fade; below 1 keeps the halo dark further from the obstacle
HALO_SMOOTHING_CELLS = 1.5  # Gaussian radius that rounds the halo and hides the 0.1 m ESDF steps
GAP_CELLS = 2  # obstacle cells at most 2 * n cells apart are joined for display
WALL_MIN_CELLS = 6  # local-grid occupied clusters smaller than this are treated as noise
MAX_OBSTACLE_POINTS = 500000
MAX_OBSTACLE_BYTES = 64 * 1024 * 1024
MAX_POINT_STEP = 1024
SELECTION_GUIDANCE = section("雷达图说明")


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


def _close(mask, radius):
    """Morphological closing of a 0/255 mask with a (2*radius+1) square window.

    The mask is padded with zeros first, so the outside of the picture counts as
    empty. r repeated 3x3 steps equal one window of 2r+1, at much lower cost.
    """
    result = ImageOps.expand(mask, border=radius, fill=0)
    for step in (ImageFilter.MaxFilter(3), ImageFilter.MinFilter(3)):
        for _ in range(radius):
            result = result.filter(step)
    return result.crop((radius, radius, radius + mask.width, radius + mask.height))


def _grow_step(mask, plus):
    """Dilate a 0/255 mask by one cell with a 3x3 square, or with a plus shape when `plus`.

    Alternating the two gives a near-circular (octagonal) growth instead of a square.
    """
    if not plus:
        return mask.filter(ImageFilter.MaxFilter(3))
    result = mask.copy()
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        shifted = Image.new("L", mask.size, 0)
        shifted.paste(mask, (dx, dy))
        result = ImageChops.lighter(result, shifted)
    return result


def read_local_grid(message):
    """Freeze a complete /g1/navigation/local_grid message; only its occupied cells are drawn.

    Source values: -1 unknown, 0 known free, 100 occupied. Free and unknown cells
    do not change the picture.
    """
    try:
        grid = read_grid(message)
    except InvalidGrid as exc:
        raise InvalidFusedMap(exc.code.replace("grid", "local_grid")) from exc
    grid.update(frame_id="map", source_topic=LOCAL_GRID_TOPIC)
    return grid


def _drop_small_clusters(mask, minimum):
    """Remove 8-connected groups of fewer than `minimum` cells from a 0/255 mask; walls survive."""
    width, height = mask.size
    pixels = mask.load()
    cells = {(x, y) for y in range(height) for x in range(width) if pixels[x, y]} if mask.getbbox() else set()
    seen = set()
    for start in cells:
        if start in seen:
            continue
        group, stack = [start], [start]
        seen.add(start)
        while stack:
            x, y = stack.pop()
            for nx in (x - 1, x, x + 1):
                for ny in (y - 1, y, y + 1):
                    if (nx, ny) in cells and (nx, ny) not in seen:
                        seen.add((nx, ny))
                        group.append((nx, ny))
                        stack.append((nx, ny))
        if len(group) < minimum:
            for cell in group:
                pixels[cell] = 0
    return mask


def _wall_plane(local, grid):
    """Occupied cells of the local grid in the ESDF image frame; (None, info) if not alignable.

    The local grid is smaller than the ESDF and rolls independently, so it is
    placed at the whole-cell offset of its origin (error is reported, at most
    half a cell). Clusters under WALL_MIN_CELLS cells are dropped as noise;
    wall lines stay.
    """
    resolution, width, height = grid["resolution_m"], grid["width"], grid["height"]
    if abs(local["resolution_m"] - resolution) > 1e-6 * resolution:
        return None, {"reason": "resolution_mismatch"}
    dx = (local["origin"]["x"] - grid["origin"]["x"]) / resolution
    dy = (local["origin"]["y"] - grid["origin"]["y"]) / resolution
    left, bottom = int(round(dx)), int(round(dy))
    occupied = bytes(255 if value == 101 else 0 for value in range(256))
    wall = _drop_small_clusters(
        _flipped(local["cells"].translate(occupied), local["width"], local["height"]), WALL_MIN_CELLS)
    mask = Image.new("L", (width, height), 0)
    mask.paste(wall, (left, height - (bottom + local["height"])))
    return mask, {"alignment_error_m": max(abs(dx - left), abs(dy - bottom)) * resolution,
                  "offset_cells": [left, bottom], "occupied_cells_drawn": mask.histogram()[255]}


def _flipped(plane, width, height):
    """Turn a row-major ROS cell plane (row 0 = lowest Y) into an image with +Y up."""
    rows = b"".join(plane[row * width:(row + 1) * width] for row in range(height - 1, -1, -1))
    return Image.frombytes("L", (width, height), rows)


def _esdf_planes(grid, width, height):
    """Split the ESDF into a near-obstacle strength plane, an obstacle-core plane and an unknown plane.

    read_grid shifts all original values by one: 0 is unknown, 2..92 are the
    distances 1 m..0 m. Only distances below HALO_RANGE_M produce shading; the
    core plane marks the zero-distance cells.
    """
    strength = [0] * 256
    for value in range(2, 93):
        distance = (92 - value) / 90.0
        strength[value] = round(255 * max(0.0, 1.0 - distance / HALO_RANGE_M))
    core = [0] * 256
    core[92] = 255
    unknown = [255 if value == 0 else 0 for value in range(256)]
    cells = grid["cells"]
    return (_flipped(cells.translate(bytes(strength)), width, height),
            _flipped(cells.translate(bytes(core)), width, height),
            _flipped(cells.translate(bytes(unknown)), width, height))


def _halo_strength(solid, halo_cells):
    """Halo strength around solid cells, fading linearly over halo_cells dilation steps."""
    ladder, grown = Image.new("L", solid.size, 0), solid
    for step in range(1, halo_cells + 1):
        grown = _grow_step(grown, plus=bool(step % 2))
        level = round(255 * (1 - step / (halo_cells + 1.0)))
        ladder = ImageChops.lighter(ladder, grown.point([0] + [level] * 255))
    return ladder


def _shade(strength, core, unknown, current, wall=None, halo_cells=7):
    """Compose the display from the planes; every plane is an 'L' image of one size.

    Obstacles are the ESDF zero-distance cells, the local grid's occupied cells and the
    current cloud, all drawn in one orange. Gaps of up to GAP_CELLS cells between them are
    joined in the same orange, and the halo is computed from all of them so every wall
    carries a shadow.
    """
    width, height = strength.size
    if wall is None:
        wall = Image.new("L", (width, height), 0)
    shaded = Image.new("RGB", (width, height), GROUND_RGB)
    if unknown.getbbox() is not None:
        shaded.paste(ESDF_UNKNOWN_RGB, mask=unknown)
    region = ImageChops.lighter(ImageChops.lighter(strength, core), ImageChops.lighter(current, wall)).getbbox()
    if region is None:
        return shaded
    margin = halo_cells + GAP_CELLS + 3
    box = (max(0, region[0] - margin), max(0, region[1] - margin),
           min(width, region[2] + margin), min(height, region[3] + margin))
    dark = ImageChops.lighter(core.crop(box), wall.crop(box))
    here = current.crop(box)
    solid = ImageChops.lighter(dark, here)
    strength_box = ImageChops.lighter(strength.crop(box), _halo_strength(solid, halo_cells))
    soft = strength_box.filter(ImageFilter.GaussianBlur(HALO_SMOOTHING_CELLS))
    # Remove the faint blur tails so the displayed halo ends where HALO_RANGE_M ends.
    soft = soft.point([0 if value < 12 else value for value in range(256)])
    alpha = soft.point([round(HALO_OPACITY * (value / 255.0) ** HALO_FALLOFF) for value in range(256)])
    part = shaded.crop(box)
    part.paste(HALO_RGB, mask=alpha)
    part.paste(OBSTACLE_RGB, mask=_close(solid, GAP_CELLS))
    shaded.paste(part, box)
    return shaded


def _fused_layers(grid, obstacles, local=None):
    """Render complete, unmarked source layers before choosing a display crop."""
    width, height, resolution = grid["width"], grid["height"], grid["resolution_m"]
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
    current = Image.new("L", (width, height), 0)
    current_pixels = current.load()
    for cell in occupied_cells:
        current_pixels[cell] = 255
    strength, core, unknown = _esdf_planes(grid, width, height)
    wall_plane, local_info = _wall_plane(local, grid) if local is not None else (None, {"reason": "not_provided"})
    image = _shade(strength, core, unknown, current, wall_plane,
                   halo_cells=int(math.ceil(HALO_RANGE_M / resolution)))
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
        "legend": {"ground": "white = ground; the colour says nothing about whether it was observed or is passable",
                   "halo": "soft gray shadow within %.1f m of an obstacle (darker = closer)" % HALO_RANGE_M,
                   "obstacles": "orange #e65100 = obstacle cells: ESDF 0 m, the local grid's occupied cells "
                                "and the current obstacle projection, gaps up to %.1f m joined"
                                % (2 * GAP_CELLS * resolution),
                   "warning": "overlay is not motion classification",
                   "selection_guidance": SELECTION_GUIDANCE},
        "esdf_encoding": "distance_0_to_1m_as_91_to_1",
        "layers_synchronized": False,
        "local_grid": dict(local_info, used=wall_plane is not None),
    }
    if wall_plane is not None:
        geometry["local_grid"]["source_topic"] = LOCAL_GRID_TOPIC
        geometry["local_grid"]["source_stamp_ns"] = local["stamp_ns"]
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


def fused_picture(grid, obstacles, *, local=None, pose=None, pose_stamp_ns=None):
    """Return the complete source picture and its unmodified map geometry."""
    image, geometry = _fused_layers(grid, obstacles, local)
    _mark_robot(image, geometry, pose, pose_stamp_ns)
    return _encode(image), geometry


def fused_observation(grid, obstacles, *, local=None, pose=None, pose_stamp_ns=None):
    """Return a compact model PNG and a complete source PNG from one snapshot.

    No interpolation is used. Crop selection sees only the original layers,
    then both pictures receive their own correctly projected robot marker.
    `local` is the optional frozen local grid whose occupied cells add wall outlines; None keeps the ESDF-only picture.
    """
    full_image, full_geometry = _fused_layers(grid, obstacles, local)
    image, geometry = adaptive_view(full_image, full_geometry, pose)
    _mark_robot(full_image, full_geometry, pose, pose_stamp_ns)
    _mark_robot(image, geometry, pose, pose_stamp_ns)
    full_encoded = _encode(full_image)
    encoded = _encode(image) if geometry["crop_applied"] else full_encoded
    return encoded, geometry, full_encoded, full_geometry
