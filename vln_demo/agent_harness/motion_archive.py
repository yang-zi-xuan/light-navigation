"""Readable records of every motion decision: where the robot was, where it went.

Both command sources share one picture style on the radar map:
* radar goals (robot_goal and the queue tools) get a zoomed decision view;
* direct moves (robot_move) get a decision view with the predicted path and,
  after they finish, a result view with the path the robot actually walked;
* every task keeps a trajectory overview coloured by who was driving and an
  index table of all decisions.

Recording is observational only. Nothing here can block or change a command:
work happens on this module's worker (or the goal archive's worker), and every
failure ends up as archive metadata. Python 3.8 is supported.
"""
from __future__ import annotations

import base64
from collections import deque
from datetime import datetime, timedelta, timezone
import hashlib
import io
import json
import math
from pathlib import Path
import threading
import time

from PIL import Image, ImageDraw

from .archive_directories import _safe_name, task_directories
from .lidar_goal_archive import _atomic_write, default_archive_dir
from .lidar_goal_trace import _font, _textbbox, _wrapped
from .motion_plan import predict_path


BEIJING = timezone(timedelta(hours=8))
ROBOT = (21, 101, 192)
RADAR = (0, 150, 136)
DIRECT = (239, 108, 0)
ACTUAL = (142, 36, 170)
IDLE = (150, 150, 150)
UNKNOWN_AREA = (205, 205, 205)
HEADER = (24, 28, 36)
TEXT = (245, 245, 245)
MUTED = (190, 196, 206)
SOURCE_NAME = {"radar": "雷达", "direct": "直控"}
MODE_COLOR = {"radar": RADAR, "direct": DIRECT, "idle": IDLE}


class ViewUnavailable(ValueError):
    pass


def _clock(ns):
    try:
        return datetime.fromtimestamp(ns / 1e9, BEIJING).strftime("%H:%M:%S")
    except (OverflowError, OSError, ValueError, TypeError):
        return "--:--:--"


def _finite(*values):
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values)


def _pose(value):
    if isinstance(value, dict) and _finite(value.get("x"), value.get("y")):
        yaw = value.get("yaw")
        return {"x": float(value["x"]), "y": float(value["y"]), "yaw": float(yaw) if _finite(yaw) else None}
    return None


def _relative(start, x, y):
    """Body-frame offset (forward, left) of a map point from ``start``."""
    dx, dy = x - start["x"], y - start["y"]
    yaw = start["yaw"] or 0.0
    return dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)


def _wrap_deg(angle):
    return (angle + 180.0) % 360.0 - 180.0


def snapshot_base(snapshot):
    """Highest-resolution radar picture of a snapshot with its geometry."""
    images = snapshot.get("images") if isinstance(snapshot, dict) else None
    views = snapshot.get("views") if isinstance(snapshot, dict) else None
    if isinstance(images, dict) and isinstance(views, dict):
        for name in ("fused_full", "fused"):
            data, geometry = images.get(name), views.get(name)
            if isinstance(data, str) and data and isinstance(geometry, dict):
                return base64.b64decode(data, validate=True), geometry
    raise ViewUnavailable("radar_image_unavailable")


class _Canvas:
    """A zoomed crop of the radar picture with map-to-pixel projection."""

    def __init__(self, png, geometry, points, *, width=960, aspect=4 / 3, margin_m=2.0, min_width_m=8.0):
        keys = ("xmin", "xmax", "ymin", "ymax")
        if not _finite(*(geometry.get(key) for key in keys)):
            raise ViewUnavailable("invalid_map_bounds")
        xmin, xmax, ymin, ymax = (float(geometry[key]) for key in keys)
        with Image.open(io.BytesIO(png)) as source:
            source.load()
            base = source.convert("RGB")
        rect = geometry.get("plot_rect") or [0, 0, base.width - 1, base.height - 1]
        if xmax <= xmin or ymax <= ymin or not _finite(*rect):
            raise ViewUnavailable("invalid_map_layout")
        self.rect = [float(v) for v in rect]
        self.bounds = (xmin, xmax, ymin, ymax)
        self.sx = (self.rect[2] - self.rect[0]) / (xmax - xmin)
        self.sy = (self.rect[3] - self.rect[1]) / (ymax - ymin)
        xs = [p[0] for p in points if _finite(p[0], p[1])]
        ys = [p[1] for p in points if _finite(p[0], p[1])]
        if not xs:
            raise ViewUnavailable("nothing_to_draw")
        left, right = min(xs) - margin_m, max(xs) + margin_m
        bottom, top = min(ys) - margin_m, max(ys) + margin_m
        span_x = max(right - left, min_width_m)
        span_y = max(top - bottom, min_width_m / aspect)
        if span_x / span_y < aspect:
            span_x = span_y * aspect
        else:
            span_y = span_x / aspect
        cx, cy = (left + right) / 2, (top + bottom) / 2
        u0, v0 = self._source(cx - span_x / 2, cy + span_y / 2)
        u1, v1 = self._source(cx + span_x / 2, cy - span_y / 2)
        u0, v0, u1, v1 = int(math.floor(u0)), int(math.floor(v0)), int(math.ceil(u1)), int(math.ceil(v1))
        crop = Image.new("RGB", (max(1, u1 - u0), max(1, v1 - v0)), UNKNOWN_AREA)
        inside = (max(u0, 0), max(v0, 0), min(u1, base.width), min(v1, base.height))
        if inside[0] < inside[2] and inside[1] < inside[3]:
            crop.paste(base.crop(inside), (inside[0] - u0, inside[1] - v0))
        height = int(round(width / aspect))
        self.image = crop.resize((width, height), Image.NEAREST)
        self.origin = (u0, v0)
        self.kx, self.ky = width / crop.width, height / crop.height
        self.metres_per_pixel = 1.0 / (self.sx * self.kx)
        self.draw = ImageDraw.Draw(self.image)
        self.viewport_m = {"xmin": cx - span_x / 2, "xmax": cx + span_x / 2,
                           "ymin": cy - span_y / 2, "ymax": cy + span_y / 2}

    def _source(self, x, y):
        xmin, _, _, ymax = self.bounds
        return self.rect[0] + (x - xmin) * self.sx, self.rect[1] + (ymax - y) * self.sy

    def px(self, x, y):
        u, v = self._source(x, y)
        return (u - self.origin[0] + 0.5) * self.kx, (v - self.origin[1] + 0.5) * self.ky

    def polyline(self, points, color, width=4):
        pixels = [self.px(p[0], p[1]) for p in points]
        if len(pixels) >= 2:
            self.draw.line(pixels, fill=color, width=width, joint="curve")

    def dashed(self, start, end, color, width=3, dash=14, gap=9):
        (x0, y0), (x1, y1) = self.px(*start), self.px(*end)
        length = math.hypot(x1 - x0, y1 - y0)
        if length < 1:
            return
        position = 0.0
        while position < length:
            a, b = position / length, min(position + dash, length) / length
            self.draw.line((x0 + (x1 - x0) * a, y0 + (y1 - y0) * a, x0 + (x1 - x0) * b, y0 + (y1 - y0) * b),
                           fill=color, width=width)
            position += dash + gap

    def arrow(self, x, y, yaw, color, length_px=46, width=5):
        u, v = self.px(x, y)
        tip = (u + length_px * math.cos(yaw), v - length_px * math.sin(yaw))
        self.draw.line((u, v) + tip, fill=color, width=width)
        side = 13
        left = (tip[0] - side * math.cos(yaw - 0.45), tip[1] + side * math.sin(yaw - 0.45))
        right = (tip[0] - side * math.cos(yaw + 0.45), tip[1] + side * math.sin(yaw + 0.45))
        self.draw.polygon([tip, left, right], fill=color)

    def dot(self, x, y, color, radius=11, label=None, outline=(255, 255, 255)):
        u, v = self.px(x, y)
        self.draw.ellipse((u - radius, v - radius, u + radius, v + radius), fill=color, outline=outline, width=2)
        if label:
            font = _font(max(12, int(radius * 1.3)))
            box = _textbbox(self.draw, (0, 0), label, font)
            self.draw.text((u - (box[2] - box[0]) / 2, v - (box[3] - box[1]) / 2 - box[1]), label,
                           font=font, fill=(255, 255, 255))

    def robot(self, pose, color=ROBOT):
        """Robot footprint (about 0.35 m radius) with a heading arrow.

        The disc also covers the small robot marker already drawn into the
        radar picture, so only one start marker is visible.
        """
        radius = max(12, 0.35 / self.metres_per_pixel)
        u, v = self.px(pose["x"], pose["y"])
        overlay = Image.new("RGBA", self.image.size, (0, 0, 0, 0))
        ImageDraw.Draw(overlay).ellipse((u - radius, v - radius, u + radius, v + radius),
                                        fill=color + (150,), outline=(255, 255, 255, 255), width=3)
        self.image.paste(Image.alpha_composite(self.image.convert("RGBA"), overlay).convert("RGB"))
        self.draw = ImageDraw.Draw(self.image)
        self.draw.ellipse((u - 6, v - 6, u + 6, v + 6), fill=color, outline=(255, 255, 255), width=2)
        if pose.get("yaw") is not None:
            self.arrow(pose["x"], pose["y"], pose["yaw"], color, length_px=max(50, radius + 30), width=6)

    def labels(self, items, avoid):
        """Numbered markers drawn last, nudged apart where they would overlap."""
        placed = [self.px(*point) for point in avoid]
        for x, y, color, text in items:
            u, v = self.px(x, y)
            for step in range(8):
                if all(math.hypot(u - a, v - b) >= 26 for a, b in placed):
                    break
                angle = math.radians(45 + 90 * step)
                u, v = u + 26 * math.cos(angle), v - 26 * math.sin(angle)
            placed.append((u, v))
            self.draw.ellipse((u - 13, v - 13, u + 13, v + 13), fill=color, outline=(255, 255, 255), width=2)
            font = _font(17)
            box = _textbbox(self.draw, (0, 0), text, font)
            self.draw.text((u - (box[2] - box[0]) / 2, v - (box[3] - box[1]) / 2 - box[1]), text,
                           font=font, fill=(255, 255, 255))

    def ring(self, x, y, color, radius=12, width=4):
        u, v = self.px(x, y)
        self.draw.ellipse((u - radius, v - radius, u + radius, v + radius), outline=color, width=width)

    def scale_bar(self):
        metres = next((m for m in (0.5, 1, 2, 5, 10, 20) if m / self.metres_per_pixel >= 70), 50)
        length = metres / self.metres_per_pixel
        x0, y0 = 18, self.image.height - 26
        self.draw.rectangle((x0 - 8, y0 - 26, x0 + length + 70, y0 + 12), fill=(255, 255, 255))
        self.draw.line((x0, y0, x0 + length, y0), fill=(0, 0, 0), width=4)
        for x in (x0, x0 + length):
            self.draw.line((x, y0 - 7, x, y0 + 7), fill=(0, 0, 0), width=2)
        self.draw.text((x0 + length + 8, y0 - 16), "{:g} m".format(metres), font=_font(18), fill=(0, 0, 0))


def _compose(canvas, title, lines, title_color):
    """Header band above the map: one large title line and a few short lines."""
    width = canvas.image.width
    probe = ImageDraw.Draw(canvas.image)
    title_font, body_font = _font(30), _font(20)
    body = [row for text in lines for row in _wrapped(probe, text, body_font, width - 36)]
    line_height = max(26, _textbbox(probe, (0, 0), "Ag测试", body_font)[3] + 8)
    header = 58 + len(body) * line_height + 12
    result = Image.new("RGB", (width, header + canvas.image.height), HEADER)
    result.paste(canvas.image, (0, header))
    draw = ImageDraw.Draw(result)
    draw.rectangle((0, 0, 10, header), fill=title_color)
    draw.text((24, 12), title, font=title_font, fill=TEXT)
    for index, row in enumerate(body):
        draw.text((24, 58 + index * line_height), row, font=body_font, fill=TEXT if index < 2 else MUTED)
    output = io.BytesIO()
    result.save(output, format="PNG")
    return output.getvalue()


def describe_segments(segments):
    parts = []
    for segment in segments:
        pieces = []
        speed = segment.get("speed", {})
        if abs(segment.get("forward_m", 0)) >= 0.005:
            pieces.append("{} {:.2f} m".format("前进" if segment["forward_m"] > 0 else "后退", abs(segment["forward_m"])))
        if abs(segment.get("left_m", 0)) >= 0.005:
            pieces.append("{} {:.2f} m".format("左移" if segment["left_m"] > 0 else "右移", abs(segment["left_m"])))
        if abs(segment.get("turn_deg", 0)) >= 0.2:
            pieces.append("{} {:.0f}°".format("左转" if segment["turn_deg"] > 0 else "右转", abs(segment["turn_deg"])))
        rate = []
        planar = math.hypot(speed.get("forward_m_s", 0), speed.get("left_m_s", 0))
        if planar > 0:
            rate.append("{:.2f} m/s".format(planar))
        if speed.get("turn_deg_s"):
            rate.append("{:.0f}°/s".format(abs(speed["turn_deg_s"])))
        parts.append("{}) {}（{}，{:.1f} s）".format(segment.get("index", len(parts) + 1), " + ".join(pieces),
                                                   "，".join(rate), segment.get("duration_s", 0)))
    return "  ".join(parts)


def render_radar_view(png, geometry, start, target, *, kind, title_time, reason, status, request_id):
    points = [(start["x"], start["y"]), (target["x"], target["y"])]
    canvas = _Canvas(png, geometry, points)
    canvas.dashed((start["x"], start["y"]), (target["x"], target["y"]), RADAR, width=4)
    canvas.dot(target["x"], target["y"], RADAR, radius=13)
    if _finite(target.get("yaw")):
        canvas.arrow(target["x"], target["y"], target["yaw"], RADAR, length_px=40, width=4)
    canvas.robot(start)
    canvas.scale_bar()
    forward, left = _relative(start, target["x"], target["y"])
    label = {"intermediate": "中间点", "final": "终点", "goal": "单目标"}.get(kind, "目标")
    lines = ["起点 ({:.2f}, {:.2f})，朝向 {}  →  {} ({:.2f}, {:.2f}){}".format(
                start["x"], start["y"], _yaw_text(start["yaw"]), label, target["x"], target["y"],
                "，到点朝向 {:.0f}°".format(math.degrees(target["yaw"])) if _finite(target.get("yaw")) else ""),
             "相对起点：前 {:.2f} m，左 {:.2f} m，直线 {:.2f} m；雷达规划路线并避障，虚线只表示方向".format(
                forward, left, math.hypot(forward, left)),
             "理由：" + (reason or "未提供"),
             "回执：{}　请求：{}".format(status, request_id),
             "图例：蓝圆（约机身大小）和箭头为当前位置与朝向，青色为雷达目标；底图为下发时的雷达图"]
    title = "雷达目标 · {} · {}".format(label, title_time)
    return _compose(canvas, title, lines, RADAR), {"viewport_m": canvas.viewport_m,
                                                    "metres_per_pixel": canvas.metres_per_pixel,
                                                    "relative": {"forward_m": forward, "left_m": left}}


def _yaw_text(yaw):
    return "{:.0f}°".format(math.degrees(yaw)) if _finite(yaw) else "未知"


def render_move_view(png, geometry, start, plan, predicted, *, title_time, reason, status, request_id, actual=None,
                     body_frame=False):
    points = [(p[0], p[1]) for p in predicted["points"]]
    if actual:
        points.extend((p["x"], p["y"]) for p in actual["samples"])
    canvas = _Canvas(png, geometry, points)
    canvas.polyline(predicted["points"], DIRECT, width=5)
    end = predicted["end"]
    canvas.arrow(end["x"], end["y"], end["yaw"], DIRECT, length_px=40, width=4)
    if actual:
        canvas.polyline([(p["x"], p["y"]) for p in actual["samples"]], ACTUAL, width=4)
        last = actual["end"]
        canvas.ring(last["x"], last["y"], ACTUAL, radius=13)
        if last.get("yaw") is not None:
            canvas.arrow(last["x"], last["y"], last["yaw"], ACTUAL, length_px=34, width=3)
    canvas.robot(start)
    canvas.labels([(e["x"], e["y"], DIRECT, str(e["index"])) for e in predicted["segment_ends"]],
                  avoid=[(start["x"], start["y"])])
    canvas.scale_bar()
    net = plan["predicted_body_displacement"]
    if body_frame:
        first = "雷达未运行，无地图位姿；按机身坐标画出（起点朝右，格子 1 m）"
    else:
        first = "起点 ({:.2f}, {:.2f})，朝向 {}  →  预计到 ({:.2f}, {:.2f})，朝向 {}".format(
            start["x"], start["y"], _yaw_text(start["yaw"]), end["x"], end["y"], _yaw_text(end["yaw"]))
    lines = [first,
             "分段：" + describe_segments(plan["segments"]),
             "合计：前 {:.2f} m，左 {:.2f} m，转 {:+.0f}°，用时 {:.1f} s；开环执行，不避障".format(
                net["forward_m"], net["left_m"], net["turn_deg"], plan["total_duration_s"])]
    if actual:
        lines.append("实际：前 {:.2f} m，左 {:.2f} m，转 {:+.0f}°；终点偏差 {:.2f} m，朝向偏差 {:+.0f}°".format(
            actual["forward_m"], actual["left_m"], actual["turn_deg"], actual["end_error_m"],
            actual["yaw_error_deg"]))
    lines.append("理由：" + (reason or "未提供"))
    lines.append("回执：{}　请求：{}".format(status, request_id))
    lines.append("图例：蓝圆为起点（约机身大小）和朝向，橙线为预计路径（数字是各段终点）"
                 + ("，紫线为实际轨迹" if actual else "，执行后另存实际轨迹图"))
    title = "直控 · {} · {}{}".format("执行结果" if actual else "下发", title_time, " · 无雷达" if body_frame else "")
    return _compose(canvas, title, lines, ACTUAL if actual else DIRECT), {
        "viewport_m": canvas.viewport_m, "metres_per_pixel": canvas.metres_per_pixel}


def body_frame_base(plan, margin_m=1.5):
    """Blank 1 m grid in the robot's own frame for moves made without a lidar map."""
    path = predict_path({"x": 0.0, "y": 0.0, "yaw": 0.0}, plan.get("segments", []))
    xs = [p[0] for p in path["points"]]
    ys = [p[1] for p in path["points"]]
    xmin, xmax = math.floor(min(xs) - margin_m - 3), math.ceil(max(xs) + margin_m + 3)
    ymin, ymax = math.floor(min(ys) - margin_m - 3), math.ceil(max(ys) + margin_m + 3)
    scale = 20
    width, height = int((xmax - xmin) * scale), int((ymax - ymin) * scale)
    image = Image.new("RGB", (width, height), (250, 250, 250))
    draw = ImageDraw.Draw(image)
    for x in range(int(xmin), int(xmax) + 1):
        u = (x - xmin) * scale
        draw.line((u, 0, u, height), fill=(150, 150, 150) if x == 0 else (222, 222, 222), width=1)
    for y in range(int(ymin), int(ymax) + 1):
        v = (ymax - y) * scale
        draw.line((0, v, width, v), fill=(150, 150, 150) if y == 0 else (222, 222, 222), width=1)
    buffer = io.BytesIO()
    image.save(buffer, format="PNG")
    geometry = {"xmin": float(xmin), "xmax": float(xmax), "ymin": float(ymin), "ymax": float(ymax),
                "plot_rect": [0, 0, width - 1, height - 1]}
    return buffer.getvalue(), geometry


def render_overview(png, geometry, samples, entries, *, title, lines):
    points = [(s["x"], s["y"]) for s in samples] + [(e["start"]["x"], e["start"]["y"]) for e in entries]
    points += [(e["goal"]["x"], e["goal"]["y"]) for e in entries if e.get("goal")]
    canvas = _Canvas(png, geometry, points, width=1280, margin_m=3.0, min_width_m=12.0)
    run = []
    for sample in samples:
        if run and (sample["mode"] != run[-1]["mode"] or sample["t"] - run[-1]["t"] > 3e9):
            canvas.polyline([(s["x"], s["y"]) for s in run], MODE_COLOR.get(run[-1]["mode"], IDLE), width=4)
            run = run[-1:] if sample["t"] - run[-1]["t"] <= 3e9 else []
        run.append(sample)
    if run:
        canvas.polyline([(s["x"], s["y"]) for s in run], MODE_COLOR.get(run[-1]["mode"], IDLE), width=4)
    for entry in entries:
        color = RADAR if entry["source"] == "radar" else DIRECT
        if entry.get("goal"):
            canvas.dashed((entry["start"]["x"], entry["start"]["y"]), (entry["goal"]["x"], entry["goal"]["y"]),
                          color, width=2, dash=8, gap=6)
            canvas.ring(entry["goal"]["x"], entry["goal"]["y"], color, radius=7, width=3)
    canvas.labels([(entry["start"]["x"], entry["start"]["y"], RADAR if entry["source"] == "radar" else DIRECT,
                    str(entry["number"])) for entry in entries], avoid=[])
    canvas.scale_bar()
    return _compose(canvas, title, lines, ROBOT), {"viewport_m": canvas.viewport_m}


class MotionArchive:
    """Worker that records direct moves and keeps per-task overviews."""

    def __init__(self, root=None, history=None, max_pending=64, result_delay_s=1.5):
        self.root = Path(root if root is not None else default_archive_dir()).expanduser().absolute()
        self._directories = task_directories(self.root)
        self.history = history
        self.max_pending = max_pending
        self.result_delay_s = result_delay_s
        self._condition = threading.Condition()
        self._pending = deque()
        self._closed = False
        self._jobs = {}
        self._tasks = {}
        self._timers = []
        self._worker = threading.Thread(target=self._run, name="motion-archive", daemon=True)
        self._worker.start()

    # ---- request lane: never touches disk or draws ----
    def enqueue_move(self, payload, receipt, *, submitted_ns, map_session_id, snapshot_factory=None):
        try:
            command_id = payload.get("request_id")
            if not isinstance(command_id, str) or not command_id:
                return {"status": "error", "error": "missing_command_id"}
            context = payload.get("archive_context") if isinstance(payload.get("archive_context"), dict) else {}
            task_id = str(context.get("task_id") or payload.get("owner_id") or "unclassified")
            request_id = str(context.get("request_id") or command_id)
            tool = "robot_relative_goal" if context.get("tool") == "robot_relative_goal" else "robot_move"
            stamp = submitted_ns if isinstance(submitted_ns, int) and submitted_ns > 0 else time.time_ns()
            date = datetime.fromtimestamp(stamp // 1000000000, timezone.utc).strftime("%Y%m%dT%H%M%S")
            basename = "{}.{:09d}Z_move_{}_{}".format(date, stamp % 1000000000, _safe_name(request_id),
                                                    hashlib.sha256(command_id.encode("utf-8")).hexdigest()[:12])
            directory = self._directories.directory_for(task_id) / "决策"
            description = {"status": "queued", "command_id": command_id, "task_id": task_id,
                           "record_path": str(directory / (basename + ".json")),
                           "view_path": str(directory / (basename + "_view.png")),
                           "result_path": str(directory / (basename + "_result.png"))}
            job = {"type": "move", "description": description, "task_id": task_id, "request_id": request_id, "tool": tool,
                   "submitted_ns": stamp, "map_session_id": map_session_id, "payload": payload,
                   "receipt": dict(receipt), "snapshot_factory": snapshot_factory}
            with self._condition:
                if command_id in self._jobs:
                    return dict(self._jobs[command_id])
                if self._closed:
                    return {"status": "error", "error": "archive_closed"}
                if len(self._pending) >= self.max_pending:
                    return {"status": "error", "error": "archive_queue_full"}
                self._jobs[command_id] = description
                self._pending.append(job)
                self._condition.notify_all()
            return dict(description)
        except Exception as exc:
            return {"status": "error", "error": "archive_enqueue_failed", "exception": type(exc).__name__}

    def lookup(self, command_id):
        with self._condition:
            description = self._jobs.get(command_id)
            return dict(description) if description is not None else None

    def close(self):
        with self._condition:
            self._closed = True
            timers, self._timers = self._timers, []
            self._condition.notify_all()
        for timer in timers:
            timer.cancel()
        if threading.current_thread() is not self._worker:
            self._worker.join(timeout=1.0)

    # ---- goal archive worker: radar decisions ----
    def note_radar(self, record, snapshot):
        """Draw the decision view of a saved radar goal and refresh the overview."""
        start = _pose(snapshot.get("pose"))
        target = record.get("target") or {}
        if start is None or not _finite(target.get("x"), target.get("y")):
            return {"status": "skipped", "reason": "pose_or_target_missing"}
        png, geometry = snapshot_base(snapshot)
        receipt = record.get("receipt") or {}
        payload = record.get("payload") or {}
        goal = {"x": float(target["x"]), "y": float(target["y"]),
                "yaw": float(target["yaw"]) if target.get("has_yaw") and _finite(target.get("yaw")) else None}
        status = _status_text(receipt)
        image, details = render_radar_view(png, geometry, start, goal, kind=record.get("kind"),
                                           title_time=_clock(record.get("submitted_ns")),
                                           reason=payload.get("reason"), status=status,
                                           request_id=record.get("request_id"))
        archive = record.get("archive") or {}
        image_path = archive.get("image_path") or ""
        path = Path(image_path[:-len("_target.png")] + "_view.png" if image_path.endswith("_target.png")
                    else str(Path(archive.get("record_path", "decision.json")).with_suffix("")) + "_view.png")
        _atomic_write(path, image)
        entry = {"key": record.get("command_id"), "source": "radar", "kind": record.get("kind"),
                 "time_ns": record.get("submitted_ns") or 0, "request_id": record.get("request_id"),
                 "session": record.get("map_session_id"), "start": start, "goal": goal,
                 "reason": payload.get("reason"), "status": status, "view": path.name,
                 "relative": details["relative"]}
        self._register(record.get("task_id") or "unclassified", entry, snapshot)
        return {"status": "saved", "path": str(path), **{key: details[key] for key in ("viewport_m", "metres_per_pixel")}}

    # ---- worker ----
    def _register(self, task_id, entry, snapshot=None, base=None):
        with self._condition:
            task = self._tasks.setdefault(task_id, {"entries": {}, "bases": {}})
            task["entries"][entry["key"]] = entry
            if base is None and snapshot is not None:
                try:
                    base = snapshot_base(snapshot)
                except Exception:
                    base = None
            if base is not None and entry.get("session"):
                task["bases"][entry["session"]] = base
            if not self._closed:
                self._pending.append({"type": "overview", "task_id": task_id})
                self._condition.notify_all()

    def _run(self):
        while True:
            with self._condition:
                while not self._pending and not self._closed:
                    self._condition.wait()
                if not self._pending:
                    return
                job = self._pending.popleft()
                if job["type"] == "overview":
                    # Coalesce: one redraw covers every queued refresh of this task.
                    self._pending = deque(item for item in self._pending
                                          if not (item["type"] == "overview" and item["task_id"] == job["task_id"]))
            try:
                {"move": self._move, "move_result": self._move_result, "overview": self._overview}[job["type"]](job)
            except Exception as exc:
                if job["type"] == "move":
                    self._finish(job, status="error", error="archive_render_or_write_failed",
                                 exception=type(exc).__name__)

    def _finish(self, job, **update):
        with self._condition:
            description = self._jobs.get(job["description"]["command_id"])
            if description is not None:
                description.update(update)

    def _move(self, job):
        description = job["description"]
        payload, receipt = job["payload"], job["receipt"]
        plan = payload.get("plan") or {}
        record = {"version": 1, "source": "direct", "command_id": description["command_id"],
                  "task_id": job["task_id"], "request_id": job["request_id"], "tool": job["tool"],
                  "submitted_ns": job["submitted_ns"], "map_session_id": job["map_session_id"],
                  "reason": payload.get("reason"), "plan": plan, "segments": payload.get("segments"),
                  "receipt": receipt}
        snapshot, error = None, None
        factory = job.get("snapshot_factory")
        if factory is None:
            error = "decision_snapshot_unavailable"
        else:
            try:
                snapshot = factory()
                if not isinstance(snapshot, dict) or not snapshot.get("ok"):
                    error = (snapshot or {}).get("error") if isinstance(snapshot, dict) else None
                    error = error or "decision_snapshot_unavailable"
                elif snapshot.get("map_session_id") != job["map_session_id"]:
                    error = "map_session_changed"
            except Exception as exc:
                error, record["snapshot_exception"] = "decision_snapshot_render_failed", type(exc).__name__
        start = _pose(snapshot.get("pose")) if snapshot and not error else None
        if start is None and not error:
            error = "snapshot_pose_missing"
        status = _status_text(receipt)
        if error and not plan.get("segments"):
            record["archive"] = dict(description, status="error", error=error)
            _atomic_write(Path(description["record_path"]),
                          json.dumps(record, ensure_ascii=False, allow_nan=False, indent=2).encode("utf-8"))
            self._finish(job, status="error", error=error)
            return
        frame = "map"
        if error:
            # No lidar map (not running or restarting): draw the planned moves in
            # the robot's own frame so the decision is still readable.
            frame, record["map_unavailable"] = "body", error
            start = {"x": 0.0, "y": 0.0, "yaw": 0.0}
            png, geometry = body_frame_base(plan)
        else:
            png, geometry = snapshot_base(snapshot)
        if start["yaw"] is None:
            start["yaw"] = 0.0
        predicted = predict_path(start, plan.get("segments", []))
        image, details = render_move_view(png, geometry, start, plan, predicted,
                                          title_time=_clock(job["submitted_ns"]), reason=payload.get("reason"),
                                          status=status, request_id=job["request_id"],
                                          body_frame=frame == "body")
        _atomic_write(Path(description["view_path"]), image)
        self._directories.persist(job["task_id"], _atomic_write)
        end = predicted["end"]
        record.update(frame=frame, start=start, predicted_end={"x": end["x"], "y": end["y"], "yaw": end["yaw"]},
                      predicted_path=[[round(p[0], 3), round(p[1], 3)] for p in predicted["points"]],
                      source_snapshot_id=(snapshot or {}).get("snapshot_id") if frame == "map" else None,
                      view=details, archive=dict(description, status="saved"))
        _atomic_write(Path(description["record_path"]),
                      json.dumps(record, ensure_ascii=False, allow_nan=False, indent=2).encode("utf-8"))
        self._finish(job, status="saved")
        entry = {"key": description["command_id"], "source": "direct", "kind": "move", "time_ns": job["submitted_ns"],
                 "request_id": job["request_id"], "session": job["map_session_id"] if frame == "map" else None,
                 "frame": frame, "start": start,
                 "goal": {"x": end["x"], "y": end["y"], "yaw": end["yaw"]}, "reason": payload.get("reason"),
                 "status": status, "view": Path(description["view_path"]).name, "plan": plan}
        self._register(job["task_id"], entry, base=(png, geometry) if frame == "map" else None)
        if receipt.get("accepted") is True and self.history is not None and frame == "map":
            delay = max(0.0, (job["submitted_ns"] - time.time_ns()) / 1e9) + plan.get("total_duration_s", 0) \
                + self.result_delay_s
            follow = {"type": "move_result", "job": job, "record": record, "predicted": predicted,
                      "base": (png, geometry), "until_ns": job["submitted_ns"]
                      + int((plan.get("total_duration_s", 0) + self.result_delay_s) * 1e9)}
            timer = threading.Timer(delay, self._enqueue, (follow,))
            timer.daemon = True
            with self._condition:
                if self._closed:
                    return
                self._timers = [t for t in self._timers if t.is_alive()] + [timer]
            timer.start()

    def _enqueue(self, job):
        with self._condition:
            if not self._closed:
                self._pending.append(job)
                self._condition.notify_all()

    def _move_result(self, follow):
        job, record, predicted = follow["job"], follow["record"], follow["predicted"]
        description = job["description"]
        samples = self.history(job["map_session_id"], job["submitted_ns"] - 300000000, follow["until_ns"]) or []
        start = record["start"]
        if len(samples) < 2:
            record["result"] = {"status": "no_pose_history"}
        else:
            last = samples[-1]
            forward, left = _relative(start, last["x"], last["y"])
            turn = _wrap_deg(math.degrees(last["yaw"] - start["yaw"])) if last.get("yaw") is not None else 0.0
            end = predicted["end"]
            plan_turn = record["plan"].get("predicted_body_displacement", {}).get("turn_deg", 0.0)
            actual = {"samples": samples, "end": last, "forward_m": forward, "left_m": left, "turn_deg": turn,
                      "end_error_m": math.hypot(last["x"] - end["x"], last["y"] - end["y"]),
                      "yaw_error_deg": _wrap_deg(turn - plan_turn)}
            png, geometry = follow["base"]
            image, _ = render_move_view(png, geometry, start, record["plan"], predicted,
                                        title_time=_clock(job["submitted_ns"]), reason=record.get("reason"),
                                        status=_status_text(record["receipt"]), request_id=job["request_id"],
                                        actual=actual)
            _atomic_write(Path(description["result_path"]), image)
            record["result"] = {"status": "saved", "path": description["result_path"],
                                "actual_end": {k: last[k] for k in ("x", "y", "yaw")},
                                "actual_body_displacement": {"forward_m": round(forward, 3), "left_m": round(left, 3),
                                                             "turn_deg": round(turn, 1)},
                                "end_error_m": round(actual["end_error_m"], 3),
                                "yaw_error_deg": round(actual["yaw_error_deg"], 1),
                                "pose_samples": len(samples)}
        _atomic_write(Path(description["record_path"]),
                      json.dumps(record, ensure_ascii=False, allow_nan=False, indent=2).encode("utf-8"))
        self._finish(job, result=record["result"].get("status"))
        with self._condition:
            task = self._tasks.get(job["task_id"])
            entry = task["entries"].get(description["command_id"]) if task else None
            if entry is not None:
                entry["result"] = record["result"]
                if record["result"].get("status") == "saved":
                    entry["result_view"] = Path(description["result_path"]).name
        self._register_refresh(job["task_id"])

    def _register_refresh(self, task_id):
        self._enqueue({"type": "overview", "task_id": task_id})

    def _overview(self, job):
        task_id = job["task_id"]
        with self._condition:
            task = self._tasks.get(task_id)
            if task is None:
                return
            entries = sorted((dict(e) for e in task["entries"].values()), key=lambda e: e["time_ns"])
            bases = dict(task["bases"])
        for number, entry in enumerate(entries, 1):
            entry["number"] = number
        directory = self._directories.directory_for(task_id)
        self._directories.persist(task_id, _atomic_write)
        sessions = []
        for entry in entries:
            if entry.get("session") and entry["session"] not in sessions:
                sessions.append(entry["session"])
        overview_names = {}
        for order, session in enumerate(sessions, 1):
            base = bases.get(session)
            group = [e for e in entries if e.get("session") == session]
            if base is None or not group:
                continue
            samples = []
            if self.history is not None:
                samples = self.history(session, group[0]["time_ns"] - 2000000000, time.time_ns()) or []
            name = "轨迹总览.png" if len(sessions) == 1 else "轨迹总览_{}.png".format(order)
            counts = {source: sum(e["source"] == source for e in group) for source in ("radar", "direct")}
            lines = ["决策 {} 次：雷达 {}，直控 {}；地图会话 {}".format(len(group), counts["radar"], counts["direct"],
                                                                session[:12]),
                     "轨迹颜色：青 = 雷达在跑，橙 = 直控，灰 = 停着；圆点数字 = 决策序号（青雷达、橙直控），虚线指向目标或直控预计终点"]
            image, _ = render_overview(base[0], base[1], samples, group,
                                       title="任务轨迹总览 · {}–{}".format(_clock(group[0]["time_ns"]),
                                                                       _clock(group[-1]["time_ns"])), lines=lines)
            _atomic_write(directory / name, image)
            overview_names[session] = name
        _atomic_write(directory / "决策索引.md", _index(entries, overview_names).encode("utf-8"))


def _status_text(receipt):
    if not isinstance(receipt, dict):
        return "未知"
    if receipt.get("accepted") is True:
        return "已受理"
    if receipt.get("accepted") is False:
        return "未受理（{}）".format(receipt.get("error") or receipt.get("reason") or "无原因")
    return "结果未知（{}）".format(receipt.get("error") or "无回执")


def _cell(text):
    return str(text if text is not None else "").replace("|", "／").replace("\n", " ")


def _index(entries, overview_names):
    rows = ["# 决策索引", "",
            "每次下发一行：从哪里出发、去哪里、由谁执行。图片在 `决策/` 目录，雷达为青色、直控为橙色。", ""]
    for session, name in overview_names.items():
        rows.append("- 地图会话 `{}`：[{}]({})".format(session[:12], name, name))
    rows += ["", "| 序号 | 时间 | 来源 | 起点 (x, y, 朝向) | 去向 | 执行结果 | 理由 | 图 |",
             "|---|---|---|---|---|---|---|---|"]
    for entry in entries:
        start = entry["start"]
        origin = ("雷达未运行，无地图位姿" if entry.get("frame") == "body" else
                  "({:.2f}, {:.2f}, {})".format(start["x"], start["y"], _yaw_text(start["yaw"])))
        goal = entry.get("goal") or {}
        if entry["source"] == "radar":
            relative = entry.get("relative") or {}
            target = "{} ({:.2f}, {:.2f})；前 {:.2f} 左 {:.2f}".format(
                {"intermediate": "中间点", "final": "终点", "goal": "目标"}.get(entry.get("kind"), "目标"),
                goal.get("x", 0), goal.get("y", 0), relative.get("forward_m", 0), relative.get("left_m", 0))
            outcome = entry.get("status")
        else:
            moves = describe_segments(entry["plan"].get("segments", []))
            target = (moves if entry.get("frame") == "body" else
                      "预计到 ({:.2f}, {:.2f})；{}".format(goal.get("x", 0), goal.get("y", 0), moves))
            result = entry.get("result") or {}
            if result.get("status") == "saved":
                actual = result["actual_body_displacement"]
                outcome = "实际 前 {:.2f} 左 {:.2f} 转 {:+.0f}°；偏差 {:.2f} m / {:+.0f}°".format(
                    actual["forward_m"], actual["left_m"], actual["turn_deg"], result["end_error_m"],
                    result["yaw_error_deg"])
            else:
                outcome = entry.get("status") + ("；执行中" if not result else "；无轨迹")
        images = ["[决策](决策/{})".format(entry["view"])]
        if entry.get("result_view"):
            images.append("[结果](决策/{})".format(entry["result_view"]))
        rows.append("| {} | {} | {} | {} | {} | {} | {} | {} |".format(
            entry["number"], _clock(entry["time_ns"]), SOURCE_NAME.get(entry["source"], entry["source"]), origin,
            _cell(target), _cell(outcome), _cell(entry.get("reason")), " ".join(images)))
    return "\n".join(rows) + "\n"
