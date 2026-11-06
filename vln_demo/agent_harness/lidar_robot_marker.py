"""Paint the observed robot pose before the map is delivered to the model.

Only a display overlay is changed; map dimensions, coordinates and source
observations are untouched. Compatible with ROS Foxy's Python 3.8/Pillow 7.
"""
import math
import numbers

from PIL import ImageDraw, ImageFont

from .lidar_grid import robot_pixel


ROBOT_RGB = (68, 156, 255)


def _finite(value):
    return isinstance(value, numbers.Real) and not isinstance(value, bool) and math.isfinite(value)


def draw_robot_marker(image, pose, geometry, pose_stamp_ns=None):
    """Draw at the actual projected pose, never at a guessed/clamped centre."""
    info = {"drawn": False, "label": "ROBOT", "color": "#449cff", "pixel": None,
            "position": None, "yaw_rad": None, "heading_drawn": False,
            "pose_stamp_ns": pose_stamp_ns if isinstance(pose_stamp_ns, int)
            and not isinstance(pose_stamp_ns, bool) and pose_stamp_ns > 0 else None,
            "position_source": "navigation_state.pose", "is_obstacle": False}
    if (not isinstance(pose, dict) or not all(_finite(pose.get(key)) for key in ("x", "y"))
            or max(abs(pose["x"]), abs(pose["y"])) > 1e9):
        info["reason"] = "robot_pose_missing_or_invalid"
        return info
    projected = robot_pixel(pose, geometry)
    u, v = projected["u"], projected["v"]
    info.update(pixel=[u, v], position={"x": float(pose["x"]), "y": float(pose["y"])})
    width, height = image.size
    left, top, right, bottom = geometry["plot_rect"]
    if not (left <= u <= right and top <= v <= bottom and 0 <= u < width and 0 <= v < height):
        info["reason"] = "robot_pose_outside_image"
        return info
    draw = ImageDraw.Draw(image)
    yaw = pose.get("yaw")
    if _finite(yaw):
        yaw = float(yaw)
        ux, uy = math.cos(yaw), -math.sin(yaw)
        tip = (u + ux*27, v + uy*27)
        tail = (tip[0] - ux*9, tip[1] - uy*9)
        draw.line((u, v, tip[0], tip[1]), fill=(9, 12, 18), width=7)
        draw.line((u, v, tip[0], tip[1]), fill=ROBOT_RGB, width=3)
        draw.polygon([tip, (tail[0] - uy*6, tail[1] + ux*6),
                      (tail[0] + uy*6, tail[1] - ux*6)], fill=ROBOT_RGB)
        info.update(yaw_rad=yaw, heading_drawn=True, heading_tip_pixel=list(tip))
    draw.ellipse((u-10, v-10, u+10, v+10), fill=(9, 12, 18), outline=(255, 255, 255), width=2)
    draw.ellipse((u-6, v-6, u+6, v+6), fill=ROBOT_RGB)
    font = ImageFont.load_default()
    if hasattr(draw, "textbbox"):
        bounds = draw.textbbox((0, 0), "ROBOT", font=font)
        label_width, label_height = bounds[2], bounds[3]
    else:
        label_width, label_height = draw.textsize("ROBOT", font=font)
    x = min(max(3, u+14), max(3, width-label_width-4))
    y = max(3, min(v+14, height-label_height-4))
    draw.rectangle((x-3, y-2, x+label_width+3, y+label_height+2), fill=(9, 12, 18))
    draw.text((x, y), "ROBOT", fill=ROBOT_RGB, font=font)
    info["drawn"] = True
    return info
