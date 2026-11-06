"""Draw a decision target on an archived radar snapshot, only for trace output.

No sensor read, tool call, network operation or motion command occurs here.
The input image and metadata remain untouched. The resulting PNG is a derived
log illustration; its dashed line is an intention indicator, never a path plan.
"""
from __future__ import annotations

import io
import math
from functools import lru_cache

from PIL import Image, ImageDraw, ImageFont


MODEL_TARGET = (255, 57, 190)
SNAPSHOT_START = (68, 156, 255)
SNAPSHOT_ACTIVE = (64, 235, 228)
ADJUSTED_ENDPOINT = (129, 244, 130)
FOOTER = (24, 28, 36)
TEXT = (240, 244, 248)
MUTED = (184, 194, 207)


class GoalOverlayUnavailable(ValueError):
    """An original map cannot safely be used as the plotting coordinate plane."""

    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _textbbox(draw, position, text, font):
    # The ROS Foxy bridge uses Pillow 7; newer Codex environments have
    # textbbox. Keep this compatibility local to typography, not geometry.
    if hasattr(draw, "textbbox"):
        return draw.textbbox(position, text, font=font)
    width, height = draw.textsize(text, font=font)
    return (position[0], position[1], position[0] + width, position[1] + height)


def _point(value):
    if not isinstance(value, dict) or not all(_finite(value.get(key)) for key in ("x", "y")):
        return None
    # Prevent floating-point overflow in projection and segment clipping. This
    # is a rendering guard, not a navigation reachability or motion constraint.
    if max(abs(value["x"]), abs(value["y"])) > 1e9:
        return None
    return float(value["x"]), float(value["y"])


def snapshot_start(metadata):
    """The observed robot pose, not the map session's historical ``start``.

    Preserve independent pose and map-layer timestamps. A reused ESDF is not
    evidence that the robot pose was sampled at the same time as that layer.
    """
    def timestamp(value):
        return value if isinstance(value, int) and not isinstance(value, bool) and value > 0 else None

    point = _point(metadata.get("pose"))
    pose_stamp = timestamp(metadata.get("pose_stamp_ns"))
    observed = timestamp(metadata.get("observation_stamp_ns", metadata.get("stamp_ns")))
    stamps = metadata.get("source_stamps_ns")
    result = {"available": point is not None, "source": "snapshot.pose",
              "source_snapshot_id": metadata.get("snapshot_id"),
              "map_session_id": metadata.get("map_session_id"), "frame_id": metadata.get("frame_id", "map"),
              "pose_stamp_ns": pose_stamp, "observation_stamp_ns": observed,
              "source_stamps_ns": {key: timestamp(value) for key, value in stamps.items()}
              if isinstance(stamps, dict) else {},
              "pose_to_observation_delta_ns": pose_stamp - observed if pose_stamp and observed else None,
              "pixel": None, "visible": None}
    if point is None:
        result["reason"] = "snapshot_pose_missing_or_invalid"
    else:
        result.update(x=point[0], y=point[1])
        yaw = metadata["pose"].get("yaw")
        result["yaw"] = float(yaw) if _finite(yaw) else None
    return result


@lru_cache(maxsize=4)
def _font(size):
    for path in (
        "C:/Windows/Fonts/msyh.ttc",
        "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            pass
    return ImageFont.load_default()


def _geometry(metadata, width, height):
    view = metadata.get("view", "fused")
    views = metadata.get("views")
    bounds = views.get(view) if isinstance(views, dict) else None
    if not isinstance(bounds, dict):
        raise GoalOverlayUnavailable("missing_map_bounds", "缺少该雷达视图的米制坐标范围，不能把目标准确画到原图。")
    if metadata.get("frame_id", "map") != "map":
        raise GoalOverlayUnavailable("unsupported_map_frame", "目标和雷达图需要使用同一 map 坐标系。")
    if bounds.get("x_right", True) is not True or bounds.get("y_up", True) is not True:
        raise GoalOverlayUnavailable("unsupported_map_axes", "雷达图坐标轴方向与当前绘图接口不一致。")
    keys = ("xmin", "xmax", "ymin", "ymax")
    if not all(_finite(bounds.get(key)) for key in keys):
        raise GoalOverlayUnavailable("invalid_map_bounds", "雷达图坐标范围不是有效有限数值。")
    xmin, xmax, ymin, ymax = (float(bounds[key]) for key in keys)
    if xmax <= xmin or ymax <= ymin:
        raise GoalOverlayUnavailable("invalid_map_bounds", "雷达图坐标范围为空或反向。")
    rect = bounds.get("plot_rect", metadata.get("plot_rect"))
    if isinstance(rect, dict):
        rect = [rect.get(key) for key in ("left", "top", "right", "bottom")]
    if rect is None and view not in {"grid", "fused"}:
        # Layout of the existing lidar_fusion.render.render_map PNG. Older
        # snapshots contain bounds and scale but predate explicit plot_rect.
        if width <= 100 or height <= 180:
            raise GoalOverlayUnavailable("invalid_map_layout", "原图过小，无法使用已有雷达绘图布局。")
        rect = [60, 65, width - 40, height - 115]
    if not isinstance(rect, (list, tuple)) or len(rect) != 4 or not all(_finite(v) for v in rect):
        raise GoalOverlayUnavailable("invalid_map_layout", "雷达图像素绘图区无效。")
    left, top, right, bottom = map(float, rect)
    if not (0 <= left < right <= width and 0 <= top < bottom <= height):
        raise GoalOverlayUnavailable("invalid_map_layout", "雷达图像素绘图区超出原图。")
    sx, sy = (right-left)/(xmax-xmin), (bottom-top)/(ymax-ymin)
    if not _finite(sx) or not _finite(sy) or sx <= 0 or sy <= 0:
        raise GoalOverlayUnavailable("invalid_map_scale", "雷达图坐标范围无法转换为有效比例尺。")
    scale = bounds.get("pixels_per_metre")
    if scale is not None and (not _finite(scale) or scale <= 0 or
            max(abs(sx-scale), abs(sy-scale)) > max(.01, float(scale)*.01)):
        raise GoalOverlayUnavailable("inconsistent_map_scale", "坐标范围、像素绘图区和比例尺不一致。")
    geometry = {"view": view, "bounds": dict(zip(keys, (xmin, xmax, ymin, ymax))),
                "plot_rect": [left, top, right, bottom], "scale_x": sx, "scale_y": sy}
    if bounds.get("view_shape") == "circle":
        circle = bounds.get("circle")
        center = _point(circle)
        if center is None or not _finite(circle.get("radius_m")) or circle["radius_m"] <= 0:
            raise GoalOverlayUnavailable("invalid_map_circle", "圆形局部图缺少有效圆心或半径。")
        if abs(sx-sy) > max(.01, sx*.01):
            raise GoalOverlayUnavailable("invalid_map_circle", "圆形局部图必须使用相同X/Y比例尺。")
        geometry["circle"] = {"center_pixel": list(_pixel(center, geometry)),
                              "radius_px": circle["radius_m"]*sx,
                              "x": center[0], "y": center[1], "radius_m": circle["radius_m"]}
    return geometry


def _pixel(point, geometry):
    x, y = point
    bounds, rect = geometry["bounds"], geometry["plot_rect"]
    return (rect[0]+(x-bounds["xmin"])*geometry["scale_x"],
            rect[1]+(bounds["ymax"]-y)*geometry["scale_y"])


def _inside(point, rect):
    return rect[0] <= point[0] <= rect[2] and rect[1] <= point[1] <= rect[3]


def _in_plot(point, geometry):
    circle = geometry.get("circle")
    return _inside(point, geometry["plot_rect"]) and (not circle or
        math.hypot(point[0]-circle["center_pixel"][0], point[1]-circle["center_pixel"][1]) <= circle["radius_px"])


def _full_source_target(point, metadata, view):
    """Project against recorded full-source geometry without guessing its extent.

    This is archive context, never a statement about observed-free space,
    planner coverage or reachability. Old snapshots may not have a full view.
    """
    views = metadata.get("views", {})
    source = views.get("fused_full")
    basis = "views.fused_full"
    if not isinstance(source, dict):
        source = views.get(view, {}).get("source_geometry")
        basis = "views.{}.source_geometry".format(view)
    if not isinstance(source, dict):
        return None, None, None
    rect = source.get("plot_rect")
    if isinstance(rect, dict):
        rect = [rect.get(key) for key in ("left", "top", "right", "bottom")]
    if not isinstance(rect, (list, tuple)) or len(rect) != 4 or not all(_finite(v) for v in rect):
        return None, None, None
    # Older complete-view metadata has a plot rectangle but no image width.
    # Its enclosing size is enough to validate the same recorded projection.
    width, height = source.get("width", rect[2]+1), source.get("height", rect[3]+1)
    if not all(_finite(value) and 1 < value <= 4000000 for value in (width, height)):
        return None, None, None
    try:
        geometry = _geometry({"frame_id": metadata.get("frame_id", "map"),
                              "view": "fused", "views": {"fused": source}}, width, height)
        pixel = _pixel(point, geometry)
        if not all(_finite(value) for value in pixel):
            return None, None, None
        return _in_plot(pixel, geometry), list(pixel), basis
    except GoalOverlayUnavailable:
        return None, None, None


def _clip_circle(start, end, circle):
    if not circle:
        return start, end
    cx, cy = circle["center_pixel"]
    dx, dy = end[0]-start[0], end[1]-start[1]
    ox, oy = start[0]-cx, start[1]-cy
    a = dx*dx+dy*dy
    if a < 1e-12:
        return (start, end) if math.hypot(ox, oy) <= circle["radius_px"] else None
    b = 2*(ox*dx+oy*dy)
    c = ox*ox+oy*oy-circle["radius_px"]**2
    discriminant = b*b-4*a*c
    if discriminant < 0:
        return None
    d = math.sqrt(discriminant)
    lo, hi = max(0., (-b-d)/(2*a)), min(1., (-b+d)/(2*a))
    if lo > hi:
        return None
    return ((start[0]+lo*dx, start[1]+lo*dy), (start[0]+hi*dx, start[1]+hi*dy))


def _clip(start, end, rect):
    """Liang–Barsky clipping, preserving direction for an off-screen target."""
    x0, y0 = start
    dx, dy = end[0]-x0, end[1]-y0
    a, b = 0.0, 1.0
    for p, q in ((-dx, x0-rect[0]), (dx, rect[2]-x0),
                 (-dy, y0-rect[1]), (dy, rect[3]-y0)):
        if abs(p) < 1e-12:
            if q < 0:
                return None
            continue
        value = q/p
        if p < 0:
            a = max(a, value)
        else:
            b = min(b, value)
        if a > b:
            return None
    return (x0+a*dx, y0+a*dy), (x0+b*dx, y0+b*dy)


def _dashed(draw, start, end, color, rect, circle=None):
    clipped = _clip(start, end, rect)
    if clipped is not None:
        clipped = _clip_circle(*clipped, circle)
    if clipped is None:
        return False
    start, end = clipped
    distance = math.hypot(end[0]-start[0], end[1]-start[1])
    if distance < 1e-8:
        return False
    for index in range(0, int(distance)+1, 17):
        a, b = index/distance, min(index+10, distance)/distance
        points = [(start[0]+(end[0]-start[0])*t, start[1]+(end[1]-start[1])*t) for t in (a, b)]
        draw.line(points, fill=(9, 12, 18), width=7)
        draw.line(points, fill=color, width=3)
    return True


def _marker(draw, point, color, label, font, image_width, below=False, image_height=None, radius=13):
    x, y = point
    inner, tick_start, tick_end = radius*8/13, radius*14/13, radius*20/13
    draw.ellipse((x-radius, y-radius, x+radius, y+radius), fill=(10, 13, 18), outline=TEXT, width=2)
    draw.ellipse((x-inner, y-inner, x+inner, y+inner), fill=color)
    draw.line((x-tick_end, y, x-tick_start, y), fill=color, width=3)
    draw.line((x+tick_start, y, x+tick_end, y), fill=color, width=3)
    draw.line((x, y-tick_end, x, y-tick_start), fill=color, width=3)
    draw.line((x, y+tick_start, x, y+tick_end), fill=color, width=3)
    if not label:
        return
    text_width = _textbbox(draw, (0, 0), label, font)[2]
    tx = min(max(8, x+17), max(8, image_width-text_width-12))
    text_height = _textbbox(draw, (0, 0), label, font)[3]
    ty = max(3, min(y+22, image_height-text_height-6)) if below and image_height else max(3, y-30)
    box = _textbbox(draw, (tx, ty), label, font)
    draw.rectangle((box[0]-4, box[1]-3, box[2]+4, box[3]+3), fill=(9, 12, 18))
    draw.text((tx, ty), label, fill=color, font=font)


def _edge_arrow(draw, start, target, geometry, color):
    left, top, right, bottom = geometry["plot_rect"]
    inset = [left+18, top+18, right-18, bottom-18]
    if inset[0] >= inset[2] or inset[1] >= inset[3]:
        inset = [left, top, right, bottom]
    if not _inside(start, inset):
        start = ((left+right)/2, (top+bottom)/2)
    circle = geometry.get("circle")
    if circle:
        circle = dict(circle, radius_px=max(1, circle["radius_px"]-18))
        if math.hypot(start[0]-circle["center_pixel"][0], start[1]-circle["center_pixel"][1]) > circle["radius_px"]:
            start = circle["center_pixel"]
    clipped = _clip(start, target, inset)
    if clipped is not None:
        clipped = _clip_circle(*clipped, circle)
    if clipped is None:
        return start
    point = clipped[1]
    angle = math.atan2(target[1]-start[1], target[0]-start[0])
    ux, uy, vx, vy = math.cos(angle), math.sin(angle), -math.sin(angle), math.cos(angle)
    triangle = [(point[0]+ux*11, point[1]+uy*11),
                (point[0]-ux*12+vx*10, point[1]-uy*12+vy*10),
                (point[0]-ux*12-vx*10, point[1]-uy*12-vy*10)]
    draw.polygon(triangle, fill=color, outline=TEXT)
    return point


def _wrapped(draw, text, font, maximum):
    lines, current = [], ""
    for character in text:
        if current and _textbbox(draw, (0, 0), current+character, font)[2] > maximum:
            lines.append(current)
            current = character
        else:
            current += character
    return lines + ([current] if current else [])


def render_goal_overlay(image_bytes, metadata, arguments, receipt, *, snapshot_active=None, font=None):
    """Return ``(derived_png_bytes, details)`` or raise GoalOverlayUnavailable.

    ``arguments`` is the model's submitted x/y, not a guessed map marker.
    ``receipt`` supplies the accepted goal ID and coordinate-session identity.
    metadata is the original observe_lidar image metadata, including view/bounds.
    """
    if not isinstance(metadata, dict) or not isinstance(arguments, dict) or not isinstance(receipt, dict):
        raise GoalOverlayUnavailable("missing_goal_context", "缺少目标或雷达图片的原始记录。")
    requested = _point(arguments)
    if requested is None:
        raise GoalOverlayUnavailable("invalid_goal_coordinates", "模型下发目标缺少有效的有限 x/y 坐标。")
    session, goal_session = metadata.get("map_session_id"), receipt.get("map_session_id")
    if not isinstance(session, str) or not session or not isinstance(goal_session, str) or not goal_session:
        raise GoalOverlayUnavailable("missing_map_session", "缺少地图会话编号，不能确定目标坐标与原图属于同一地图。")
    if session != goal_session:
        raise GoalOverlayUnavailable("map_session_mismatch", "目标与该雷达图片来自不同地图会话，不能叠加。")
    try:
        with Image.open(io.BytesIO(image_bytes)) as original:
            original.load()
            canvas = original.convert("RGB")
    except Exception as exc:
        raise GoalOverlayUnavailable("invalid_map_image", "雷达原图无法解码。") from exc
    width, height = canvas.size
    geometry = _geometry(metadata, width, height)
    draw = ImageDraw.Draw(canvas)
    font = font or _font(20)
    goal_id = str(receipt.get("goal_id") or "编号未返回")
    accepted = receipt.get("accepted")
    kind = arguments.get("archive_kind")
    point_label = {"intermediate": "WAYPOINT", "final": "FINAL TARGET"}.get(kind, "MODEL TARGET")
    status = "accepted" if accepted is True else "rejected" if accepted is False else "unknown"
    target_pixel = _pixel(requested, geometry)
    if not all(_finite(value) for value in target_pixel):
        raise GoalOverlayUnavailable("invalid_goal_projection", "目标的图像投影超出有限数值范围，不能安全绘制；原始 map 坐标不作改写。")
    visible = _in_plot(target_pixel, geometry)
    full_visible, full_pixel, full_basis = _full_source_target(requested, metadata, geometry["view"])
    start_info = snapshot_start(metadata)
    robot = _point(start_info) if start_info["available"] else None
    robot_pixel = _pixel(robot, geometry) if robot else None
    source_marker = metadata.get("views", {}).get(geometry["view"], {}).get("robot_marker", {})
    marker_pixel = source_marker.get("pixel") if isinstance(source_marker, dict) else None
    has_robot_marker = (isinstance(source_marker, dict) and source_marker.get("drawn") is True and robot_pixel is not None
                        and isinstance(marker_pixel, list) and len(marker_pixel) == 2
                        and all(_finite(value) for value in marker_pixel)
                        and math.hypot(marker_pixel[0]-robot_pixel[0], marker_pixel[1]-robot_pixel[1]) < .1)
    start_info["marker_label"] = "ROBOT" if has_robot_marker else "START"
    # Close goals in a large full-resolution map still need two legible points;
    # shrink only the overlay markers, never zoom or resample the basemap.
    marker_radius = min(13, max(3, math.hypot(target_pixel[0]-robot_pixel[0],
                                           target_pixel[1]-robot_pixel[1])/4)) if robot_pixel else 13
    line_drawn = False
    if robot_pixel:
        start_info.update(pixel=list(robot_pixel), visible=_in_plot(robot_pixel, geometry))
        line_drawn = _dashed(draw, robot_pixel, target_pixel, MODEL_TARGET,
                            geometry["plot_rect"], geometry.get("circle"))
        if start_info["visible"]:
            _marker(draw, robot_pixel, SNAPSHOT_START, "" if has_robot_marker else "START", font, width,
                    below=True, image_height=height, radius=marker_radius)
    warnings = []
    if not start_info["available"]:
        warnings.append("取图快照缺少有效机器人位姿，未绘制 START 或起终点连线。")
    elif not start_info["visible"]:
        warnings.append("取图时起点位于原图范围外，起终点连线仅显示图内部分，底图范围不变。")
    if start_info["available"] and start_info["pose_stamp_ns"] is None:
        warnings.append("起点位姿时间戳未提供，不以图片时间或保存时间代替。")
    active = snapshot_active if snapshot_active is not None else metadata.get("active_goal")
    active_info = None
    if isinstance(active, dict):
        if active.get("map_session_id") == session:
            active_point = _point(active.get("actual_endpoint")) or _point(active)
            if active_point:
                active_pixel = _pixel(active_point, geometry)
                if _in_plot(active_pixel, geometry):
                    _marker(draw, active_pixel, SNAPSHOT_ACTIVE, "ACTIVE (snapshot)", font, width)
                active_info = {"goal_id": active.get("goal_id"), "x": active_point[0], "y": active_point[1],
                               "status": active.get("status"), "visible": _in_plot(active_pixel, geometry)}
        else:
            warnings.append("快照执行目标缺少匹配的地图会话，未叠加该执行目标。")
    adjusted = _point(receipt.get("actual_endpoint")) if receipt.get("goal_id") else None
    if adjusted is None and active_info and active_info["goal_id"] == receipt.get("goal_id"):
        adjusted = _point(active.get("actual_endpoint"))
    adjusted_info = None
    if adjusted and math.hypot(adjusted[0]-requested[0], adjusted[1]-requested[1]) > 1e-7:
        endpoint_pixel = _pixel(adjusted, geometry)
        if _in_plot(endpoint_pixel, geometry):
            _marker(draw, endpoint_pixel, ADJUSTED_ENDPOINT, "PLANNED END", font, width)
        adjusted_info = {"x": adjusted[0], "y": adjusted[1]}
    if visible:
        marker_pixel = target_pixel
        _marker(draw, target_pixel, MODEL_TARGET, point_label, font, width, radius=marker_radius)
    else:
        left, top, right, bottom = geometry["plot_rect"]
        marker_pixel = _edge_arrow(draw, robot_pixel or ((left+right)/2, (top+bottom)/2),
                                   target_pixel, geometry, MODEL_TARGET)
        _marker(draw, marker_pixel, MODEL_TARGET, "TARGET OUTSIDE VIEW", font, width)
        # The marker's filled centre remains legible; redraw its directional tip.
        _edge_arrow(draw, robot_pixel or ((left+right)/2, (top+bottom)/2), target_pixel, geometry, MODEL_TARGET)
    status_text = {"accepted": "已接受；尚不代表已规划完成或已到达",
                   "rejected": "未接受；该点不是已执行目标",
                   "unknown": "接收结果未知；不能据此认定正在执行"}[status]
    lines = ["模型本轮下发目标：({:.2f}, {:.2f}) m　编号：{}".format(*requested, goal_id),
             "接收状态："+status_text,
             "紫红色 {} 为本次提交点；虚线仅表示意图方向，不是避障规划路径。".format(point_label),
             "底图为本次决策实际读取的栅格；本轮下发目标以紫红标记和目标编号为准。"]
    lines.append("结合视觉细节、雷达广视角和远距离信息、手机导航规划终点与中间点，尽量做有依据的长距离规划。雷达可能受环境与硬件影响，近处可能有较大噪声；仍遵守底层避障和停止约束。")
    if start_info["available"]:
        lines.append("蓝色 {} 为该决策快照的机器人起点：({:.2f}, {:.2f}) m；连线为起点到本次目标的方向示意。".format(
            start_info["marker_label"], *robot))
        lines.append("起点位姿时间(ns)：{}；与原观测时间差(ns)：{}；各地图层时间分别保留，不代表同步采样。".format(
            start_info["pose_stamp_ns"] if start_info["pose_stamp_ns"] is not None else "未提供",
            start_info["pose_to_observation_delta_ns"] if start_info["pose_to_observation_delta_ns"] is not None else "未提供"))
        if robot == requested:
            lines.append("起点与目标重合，紫红目标标记覆盖起点中心，无可绘制的方向线段。")
    if kind in ("intermediate", "final", "goal"):
        lines.insert(1, "本次点类型：{}；路点编号：{}".format(
            {"intermediate": "中间点", "final": "终点", "goal": "单目标"}[kind],
            arguments.get("waypoint_id") or "无"))
    if not visible:
        lines.append("目标位于本次模型图片范围外，边缘箭头只表示方向，不是目标真实位置；真实 map 坐标保持不变，底图范围和比例尺保持不变。")
        if full_visible is True:
            lines.append("目标在完整原图范围内；是否可规划和执行仍以底层实际回执为准。")
        elif full_visible is False:
            lines.append("目标也在完整原图范围外；边缘箭头不表示已完成图外规划或已确认可通行。")
        else:
            lines.append("快照未提供有效完整原图范围，不推断目标是否位于完整原图内。")
    yaw = arguments.get("yaw_deg")
    if _finite(yaw):
        lines.append("模型请求到点朝向：{:.1f}°（map +Z 逆时针为正）".format(yaw))
    if active_info:
        lines.append("青色 ACTIVE 为取图时执行目标：{}，({:.2f}, {:.2f}) m；不是本轮新目标的执行确认。".format(
            active_info["goal_id"], active_info["x"], active_info["y"]))
    if adjusted_info:
        lines.append("绿色 PLANNED END 为同编号已报告的调整终点：({:.2f}, {:.2f}) m。".format(*adjusted))
    lines.append("原图视图：{}；快照：{}；原观测时间(ns)：{}".format(
        geometry["view"], metadata.get("snapshot_id", "未提供"), metadata.get("observation_stamp_ns", metadata.get("stamp_ns", "未提供"))))
    lines.extend(warnings)
    wrapped = [line for text in lines for line in _wrapped(draw, text, font, width-32)]
    line_height = max(24, _textbbox(draw, (0, 0), "Ag测试", font)[3]+7)
    result = Image.new("RGB", (width, height+26+len(wrapped)*line_height), FOOTER)
    result.paste(canvas, (0, 0))
    result_draw = ImageDraw.Draw(result)
    result_draw.line((0, height, width, height), fill=MODEL_TARGET, width=3)
    for index, line in enumerate(wrapped):
        result_draw.text((16, height+12+index*line_height), line, font=font,
                         fill=TEXT if index < 2 else MUTED)
    output = io.BytesIO()
    result.save(output, format="PNG")
    details = {"kind": "model_goal_overlay", "goal_id": receipt.get("goal_id"),
               "point_kind": kind, "waypoint_id": arguments.get("waypoint_id"),
               "map_session_id": session, "source_snapshot_id": metadata.get("snapshot_id"),
               "observation_stamp_ns": metadata.get("observation_stamp_ns", metadata.get("stamp_ns")),
               "requested": {"x": requested[0], "y": requested[1]}, "accepted": accepted,
               "status": status, "accepted_is_not_arrival": True, "target_visible": visible,
               "target_outside_view": not visible,
               "target_in_full_source": full_visible, "target_full_source_pixel": full_pixel,
               "full_source_geometry_basis": full_basis,
               "marker_is_direction_only": not visible,
               "target_pixel": list(target_pixel), "marker_pixel": list(marker_pixel),
               "decision_start": start_info,
               "intent_line_drawn": line_drawn,
               "intention_line": {"kind": "start_to_requested_target", "is_planned_path": False,
                                  "is_executed_path": False, "drawn": line_drawn,
                                  "points_map": [list(robot), list(requested)] if robot else [],
                                  "points_pixel": [list(robot_pixel), list(target_pixel)] if robot_pixel else []},
               "snapshot_active": active_info,
               "adjusted_endpoint": adjusted_info, "source_image_size": [width, height],
               "output_size": list(result.size), "warnings": warnings, "legend_lines": lines,
               **geometry}
    return output.getvalue(), details
