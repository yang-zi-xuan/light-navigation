"""Lossless whole-window OccupancyGrid pictures, with no ROS node or map fusion.

One published cell becomes one image pixel. Only the Y row order changes so
map +X points right and map +Y points up. Python 3.8 is supported.
"""
import base64
import array
import io
import math
import numbers

from PIL import Image


GRID_TOPIC = "/g1/navigation/local_grid"
MAX_GRID_CELLS = 4000000


class InvalidGrid(ValueError):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


def _finite(value):
    return (isinstance(value, numbers.Real) and not isinstance(value, bool)
            and math.isfinite(value))


def read_grid(message):
    """Validate and freeze one complete ROS message; never merge with older data."""
    try:
        info, header = message.info, message.header
        width, height = info.width, info.height
        if (not all(isinstance(v, numbers.Integral) and not isinstance(v, bool)
                    and v >= 2 for v in (width, height))
                or width * height > MAX_GRID_CELLS):
            raise InvalidGrid("invalid_grid_dimensions")
        width, height = int(width), int(height)
        resolution = info.resolution
        if not _finite(resolution) or resolution <= 0 or not math.isfinite(1.0 / resolution):
            raise InvalidGrid("invalid_grid_resolution")
        if header.frame_id != "map":
            raise InvalidGrid("unsupported_grid_frame")
        origin = info.origin
        position = (origin.position.x, origin.position.y, origin.position.z)
        quaternion = (origin.orientation.x, origin.orientation.y,
                      origin.orientation.z, origin.orientation.w)
        if (not all(_finite(value) for value in position + quaternion)
                or max(abs(value) for value in position) > 1e9):
            raise InvalidGrid("invalid_grid_origin")
        # The pixel-goal protocol uses fixed map X/Y axes. Do not silently
        # discard a rotated origin or a malformed, non-unit quaternion.
        if (max(abs(value) for value in quaternion[:3]) > 1e-7
                or abs(abs(quaternion[3]) - 1.0) > 1e-7):
            raise InvalidGrid("unsupported_grid_rotation")
        sec, nanos = header.stamp.sec, header.stamp.nanosec
        if (not all(isinstance(v, numbers.Integral) and not isinstance(v, bool)
                    for v in (sec, nanos)) or sec < 0 or not 0 <= nanos < 1000000000
                or sec * 1000000000 + nanos <= 0):
            raise InvalidGrid("invalid_grid_stamp")
        stamp = int(sec) * 1000000000 + int(nanos)
        data = message.data
        if len(data) != width * height:
            raise InvalidGrid("invalid_grid_data_length")
        # ROS uses array('b'); validate and freeze its buffer in C rather than
        # walking 255k Python objects on the shared sensor callback thread.
        if isinstance(data, array.array) and data.typecode == "b":
            raw = data.tobytes()
            allowed = bytes(0 if value <= 100 or value == 255 else 1 for value in range(256))
            if b"\x01" in raw.translate(allowed):
                raise InvalidGrid("invalid_grid_occupancy")
            cells = raw.translate(bytes((value + 1) % 256 for value in range(256)))
        else:
            if any(not isinstance(v, numbers.Integral) or isinstance(v, bool)
                   or not -1 <= v <= 100 for v in data):
                raise InvalidGrid("invalid_grid_occupancy")
            # Shift by one to keep unknown (-1) in an immutable byte buffer.
            cells = bytes(int(value) + 1 for value in data)
        x, y = float(position[0]), float(position[1])
        resolution = float(resolution)
        xmax, ymax = x + width * resolution, y + height * resolution
        if (not all(math.isfinite(value) and abs(value) <= 1e9 for value in (xmax, ymax))
                or xmax <= x or ymax <= y
                or x + .5 * resolution >= x + (width - .5) * resolution
                or y + .5 * resolution >= y + (height - .5) * resolution):
            raise InvalidGrid("invalid_grid_bounds")
        return {"width": width, "height": height, "resolution_m": resolution,
                "origin": {"x": x, "y": y, "z": float(position[2])},
                "stamp_ns": stamp, "cells": cells,
                "bounds_m": {"xmin": x, "xmax": xmax, "ymin": y, "ymax": ymax}}
    except InvalidGrid:
        raise
    except (AttributeError, TypeError, ValueError, OverflowError) as exc:
        raise InvalidGrid("invalid_grid_message") from exc


def grid_picture(grid):
    """Return the exact cell image and its map-coordinate projection geometry."""
    width, height, resolution = grid["width"], grid["height"], grid["resolution_m"]
    # Unknown is neutral gray, known free white, occupied/probability darker.
    palette = bytes([127] + [round(255 * (1 - value / 100.0)) for value in range(101)]
                    + [0] * 154)
    grayscale = grid["cells"].translate(palette)
    rows = b"".join(grayscale[y * width:(y + 1) * width]
                    for y in range(height - 1, -1, -1))
    output = io.BytesIO()
    Image.frombytes("L", (width, height), rows).save(output, format="PNG")
    x, y = grid["origin"]["x"], grid["origin"]["y"]
    geometry = {"xmin": x + .5 * resolution, "xmax": x + (width - .5) * resolution,
                "ymin": y + .5 * resolution, "ymax": y + (height - .5) * resolution,
                "plot_rect": [0, 0, width - 1, height - 1],
                "width": width, "height": height, "pixels_per_metre": 1.0 / resolution,
                "x_right": True, "y_up": True, "view_shape": "rectangle",
                "pixel_reference": "cell_center", "source_grid_topic": GRID_TOPIC,
                "resolution_m": resolution, "grid_bounds_m": dict(grid["bounds_m"]),
                "grid_origin": dict(grid["origin"]), "source_grid_stamp_ns": grid["stamp_ns"],
                "crop_applied": False}
    return base64.b64encode(output.getvalue()).decode("ascii"), geometry


def robot_pixel(pose, geometry):
    """Locate the separately reported robot pose without painting over cells."""
    if not isinstance(pose, dict) or not all(_finite(pose.get(key)) for key in ("x", "y")):
        return None
    scale = geometry["pixels_per_metre"]
    return {"u": (pose["x"] - geometry["xmin"]) * scale,
            "v": (geometry["ymax"] - pose["y"]) * scale,
            "yaw": pose.get("yaw") if _finite(pose.get("yaw")) else None}
