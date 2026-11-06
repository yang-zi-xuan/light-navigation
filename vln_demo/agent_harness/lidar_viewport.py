"""Lossless display crop of uniform ESDF margins; never resize map cells.

The complete source image remains a separate archive. White is a saturated
distance value and gray is unknown: removing a uniform border does not label
either as observed free. Compatible with Python 3.8/Pillow 7.
"""
import copy
import math
import numbers

from PIL import Image, ImageChops

from .lidar_grid import robot_pixel


PADDING_M = 3.0
MIN_WINDOW_M = 30.0
ROBOT_CONTEXT_M = 5.0
BACKGROUND_COLORS = {(255, 255, 255), (127, 127, 127)}


def _interval(low, high, minimum, limit):
    """Cover inclusive pixel centers with a bounded, exclusive-right interval."""
    start, stop = math.floor(low), math.ceil(high) + 1
    missing = max(0, minimum - (stop - start))
    start -= missing // 2
    stop += missing - missing // 2
    if start < 0:
        stop -= start
        start = 0
    if stop > limit:
        start -= stop - limit
        stop = limit
    return max(0, start), min(limit, stop)


def adaptive_view(image, source_geometry, pose):
    """Return an unresampled view containing every non-background source cell.

    Only a provably uniform outer margin can be removed. The robot's valid
    map position and context are included even when the image is uniform.
    Source geometry and pixels are never mutated; draw the robot afterwards.
    """
    geometry = copy.deepcopy(source_geometry)
    width, height = image.size
    scale = geometry["pixels_per_metre"]
    crop = [0, 0, width, height]
    background = tuple(image.getpixel((0, 0)))
    finite_pose = (isinstance(pose, dict) and all(
        isinstance(pose.get(key), numbers.Real) and not isinstance(pose[key], bool)
        and math.isfinite(pose[key]) and abs(pose[key]) <= 1e9 for key in ("x", "y")))
    projected = robot_pixel(pose, geometry) if finite_pose else None
    reason = "robot_pose_missing_or_invalid"
    content = None
    if projected is not None:
        u, v = projected["u"], projected["v"]
        if not (0 <= u <= width - 1 and 0 <= v <= height - 1):
            reason = "robot_pose_outside_source"
        elif background not in BACKGROUND_COLORS:
            reason = "border_is_not_uniform_background"
        else:
            # A bounding box of *all* differences proves that every removed
            # source pixel has the reported background value. Unknown regions,
            # small obstacles and far-away individual points are all retained.
            content = ImageChops.difference(image, Image.new("RGB", image.size, background)).getbbox()
            radius = ROBOT_CONTEXT_M * scale
            xlo, xhi, ylo, yhi = u - radius, u + radius, v - radius, v + radius
            if content is not None:
                left, top, right, bottom = content
                padding = PADDING_M * scale
                xlo, xhi = min(xlo, left-padding), max(xhi, right-1+padding)
                ylo, yhi = min(ylo, top-padding), max(yhi, bottom-1+padding)
            minimum = max(2, int(math.ceil(MIN_WINDOW_M * scale)))
            left, right = _interval(xlo, xhi, min(width, minimum), width)
            top, bottom = _interval(ylo, yhi, min(height, minimum), height)
            crop = [left, top, right, bottom]
            reason = "uniform_margin_removed" if crop != [0, 0, width, height] else "content_requires_full_extent"
    left, top, right, bottom = crop
    cropped_width, cropped_height = right-left, bottom-top
    source_keys = ("xmin", "xmax", "ymin", "ymax", "width", "height", "plot_rect",
                   "pixels_per_metre", "resolution_m", "grid_bounds_m", "grid_origin",
                   "x_right", "y_up", "pixel_reference")
    geometry["source_geometry"] = {key: copy.deepcopy(source_geometry[key])
                                   for key in source_keys if key in source_geometry}
    geometry.update(xmin=source_geometry["xmin"]+left/scale,
                    xmax=source_geometry["xmax"]-(width-right)/scale,
                    ymax=source_geometry["ymax"]-top/scale,
                    ymin=source_geometry["ymin"]+(height-bottom)/scale,
                    width=cropped_width, height=cropped_height,
                    plot_rect=[0, 0, cropped_width-1, cropped_height-1],
                    crop_applied=crop != [0, 0, width, height], resampling_applied=False)
    geometry["view_transform"] = {
        "mode": "uniform_border_crop", "source_size_px": [width, height],
        "crop_rect_px": crop, "crop_rect_convention": "left_top_inclusive_right_bottom_exclusive",
        "output_size_px": [cropped_width, cropped_height], "scale_x": 1.0, "scale_y": 1.0,
        "source_resolution_m": source_geometry["resolution_m"],
        "resolution_m": source_geometry["resolution_m"],
        "background_rgb": list(background), "removed_pixels_uniform": True,
        "removed_pixel_count": width*height-cropped_width*cropped_height,
        "content_bbox_px": list(content) if content is not None else None,
        "reason": reason, "padding_m": PADDING_M, "min_window_m": MIN_WINDOW_M,
        "robot_context_m": ROBOT_CONTEXT_M,
        "pixel_to_map": "x=xmin+u/pixels_per_metre; y=ymax-v/pixels_per_metre",
        "pixel_to_source": "u_source=u+crop_rect_px[0]; v_source=v+crop_rect_px[1]",
    }
    geometry["robot_pixel"] = robot_pixel(pose, geometry) if finite_pose else None
    return image.crop(tuple(crop)), geometry
