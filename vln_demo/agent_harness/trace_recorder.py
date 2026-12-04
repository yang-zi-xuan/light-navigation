"""把每一轮 Agent 调用画成一张调试图。

`run_harness.sh` 启动本模块。本模块再进入原来的 Agent。一轮是一次
业务决策轮次；同轮的多个 `Runner.run` 片段共用时间基准。绘图在单独线程里进行。
Livox 的观测不进入画面。
"""
from __future__ import annotations

import atexit
import asyncio
import base64
import contextlib
import copy
import io
import json
import math
import os
import queue
import re
import sys
import threading
import time
import traceback
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace
from .runtime_policy import INFORMATION_BATCH_LIMIT
from .http_timing import http_phases, install_http_probe, split_for_window as _http_split_for_window

from .phone_context import prefetched_phone_from_input
from .trace_image_labels import image_source_title, image_request_title
from .trace_goal_summary import enrich_image_metadata, prepare_goal_visual, render_prepared_goal_visual

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:  # 缺绘图库时仍让 Agent 启动，只是不记图。
    Image = None
    ImageDraw = None
    ImageFont = None

ROOT = Path(__file__).resolve().parents[1]
CANVAS_WIDTH = 1680
MARGIN = 16
GAP = 12
HEADER_HEIGHT = 88
IMAGE_PANEL_HEIGHT = 480
IMAGE_COLUMNS = 2
QUEUE_SIZE = 8
PROGRESS_INTERVAL_S = 15.0

BG = (24, 26, 28)
PANEL = (36, 40, 46)
PLACEHOLDER = (48, 52, 58)
BORDER = (68, 74, 82)
TEXT = (232, 234, 236)
MUTED = (168, 174, 182)
ACCENT = (126, 190, 255)
WARN = (232, 140, 128)

IMAGE_SLOTS = (
    ("observe_phone_image", "手机普通图"),
    ("observe_phone_image_hd", "手机高清图"),
    ("observe_d435", "D435 深度"),
    ("observe_realsense_color", "RealSense 彩色"),
)
OPTIONAL_IMAGE_SLOTS = (
    ("observe_pocket3_image", "Pocket 3 普通图"),
    ("observe_pocket3_image_hd", "Pocket 3 高清图"),
)
TEXT_LABELS = {
    "step": "step",
    "set_lidar_goal": "雷达绝对目标",
    "observe_lidar": "雷达二维地图与状态",
    "sensor_health": "传感器状态",
    "observe_phone_gps": "手机 GPS",
    "observe_pocket3_state": "Pocket 3 状态",
    "set_pocket3_control": "Pocket 3 控制",
    "observe_pocket3_at": "Pocket 3 指定方向取图",
    "answer_user": "回答用户",
}
_POCKET_IMAGE_NAMES = {name for name, _ in OPTIONAL_IMAGE_SLOTS}
_POCKET_TOOLS = _POCKET_IMAGE_NAMES | {"observe_pocket3_at", "observe_pocket3_state", "set_pocket3_control"}
_POCKET_STREAMS = {"low": "observe_pocket3_image", "hd": "observe_pocket3_image_hd"}
_POCKET_STATE_MARKER = "[Pocket 3 初始云台状态]"
_CAPTION_KEYS = ("ok", "accepted", "age_ms", "error", "center_m", "valid_fraction", "min_m")
_FONT_FACE: tuple[str, int] | None = None
_FONTS: dict[int, object] = {}


@dataclass
class ToolTiming:
    name: str
    seconds: float | None = None
    kind: str = "mcp"
    network_s: float | None = None
    server_s: float | None = None
    estimate: bool = False
    started_s: float | None = None
    ended_s: float | None = None
    started_at: str = ""
    ended_at: str = ""
    call_id: str = ""
    model_request: int | None = None
    batch: int | None = None
    phases: dict = field(default_factory=dict)
    unattributed_s: float | None = None


@dataclass
class ToolSnap:
    name: str
    label: str
    arguments: str = ""
    text: str = ""
    image: bytes | None = None
    count: int = 0
    decode_error: bool = False
    call_count: int = 0
    pending_count: int = 0
    prefetched: bool = False


@dataclass
class Frame:
    kind: str
    prompt: str
    when: str
    sequence: list[str]
    images: dict[str, ToolSnap]
    texts: list[ToolSnap]
    model_text: str
    error: str
    calls: list[ToolTiming] = field(default_factory=list)
    total_s: float | None = None
    index: int = 0
    pocket3: dict = field(default_factory=dict)
    phone_prefetch: dict = field(default_factory=dict)


@dataclass
class AutonomousImage:
    key: str
    source: str
    label: str
    image: bytes | None = None
    metadata: dict = field(default_factory=dict)
    history: bool = False
    count: int = 1
    record_id: str = ""


@dataclass
class AutonomousCall:
    call_id: str
    name: str
    arguments: dict
    batch: int
    record_id: str = ""
    result_record_id: str = ""
    text: str = ""
    images: list[AutonomousImage] = field(default_factory=list)
    model_request: int | None = None
    seconds: float | None = None
    label: str = ""


@dataclass
class AutonomousFrame:
    index: int
    when: str
    prompt: str
    batch_calls: list[AutonomousCall]
    images: list[AutonomousImage]
    batches_used: int
    model_count: int
    raw_record_ids: list[str]
    terminal: dict
    error: str = ""
    total_s: float | None = None
    kind: str = "nav"
    cycle: int | None = None
    task_id: str = ""
    calls: list[ToolTiming] = field(default_factory=list)
    batch_limit: int = INFORMATION_BATCH_LIMIT
    goal: str = ""
    model_records: dict = field(default_factory=dict)
    image_requests: list[dict] = field(default_factory=list)
    goal_visual: dict | None = None


@dataclass
class ReferenceInitializationEntry:
    reference_id: str
    name: str
    source_path: str
    image_id: str = ""
    image_record_id: str = ""
    description_record_id: str = ""
    image: bytes | None = None
    metadata: dict = field(default_factory=dict)
    description: str = ""
    status: str = ""
    error: str = ""
    annotation: dict = field(default_factory=dict)
    annotation_status: str = ""


@dataclass
class ReferenceInitializationFrame:
    request_id: str
    status: str
    entries: list[ReferenceInitializationEntry]
    record_ids: list[str] = field(default_factory=list)
    calls: list[ToolTiming] = field(default_factory=list)
    total_s: float | None = None
    error: str = ""
    index: int = 0
    when: str = ""
    kind: str = "reference_init"


AUTONOMOUS_IMAGES_PER_PAGE = 6


def _leaf(name: str) -> str:
    return name.replace(":", ".").replace("/", ".").split(".")[-1]


def _is_livox(name: str) -> bool:
    return "livox" in name.lower()


def _drop_livox(value):
    if isinstance(value, dict):
        return {key: _drop_livox(item) for key, item in value.items() if "livox" not in str(key).lower()}
    if isinstance(value, list):
        return [_drop_livox(item) for item in value]
    return value


def _clean_text(text: str) -> str:
    raw = text.strip()
    if not raw:
        return ""
    try:
        data = json.loads(raw)
    except json.JSONDecodeError:
        return raw
    return json.dumps(_drop_livox(data), ensure_ascii=False, separators=(", ", ": "))


def _call_id(item) -> str:
    cid = getattr(item, "call_id", None)
    return str(cid) if cid else f"item-{id(item)}"


def _arguments(item) -> str:
    raw = getattr(item, "raw_item", None)
    value = raw.get("arguments") if isinstance(raw, dict) else getattr(raw, "arguments", None)
    if isinstance(value, dict):
        value = json.dumps(value, ensure_ascii=False)
    if not isinstance(value, str) or not value.strip() or value.strip() == "{}":
        return ""
    return _clean_text(value)[:500]


def _part_kind(part) -> str:
    if isinstance(part, dict):
        return str(part.get("type") or "")
    return str(getattr(part, "type", "") or "")


def _part_text(part) -> str:
    if isinstance(part, str):
        return part
    kind = _part_kind(part)
    if kind not in {"", "text", "input_text"}:
        return ""
    value = part.get("text") if isinstance(part, dict) else getattr(part, "text", None)
    return "" if value is None else str(value)


def _image_url(part) -> str:
    value = part.get("image_url") if isinstance(part, dict) else getattr(part, "image_url", None)
    if isinstance(value, dict):
        nested = value.get("url")
        return nested if isinstance(nested, str) else ""
    return value if isinstance(value, str) else ""


def _decode_data_url(url: str) -> bytes | None:
    if not url.startswith("data:"):
        return None
    header, separator, payload = url.partition(",")
    if not separator or not header.startswith("data:"):
        return None
    try:
        data = base64.b64decode(payload, validate=False)
    except Exception:
        return None
    return data or None


def _parts(output) -> list:
    if output is None:
        return []
    if isinstance(output, str):
        # MCP hooks may receive a serialized CallToolResult while the final
        # Runner result supplies already-normalized content parts.
        if output.lstrip().startswith(("{", "[")):
            try:
                decoded = json.loads(output)
                if isinstance(decoded, list) or isinstance(decoded, dict) and "content" in decoded:
                    return _parts(decoded)
            except (ValueError, TypeError):
                pass
        return [output]
    content = output.get("content") if isinstance(output, dict) else getattr(output, "content", None)
    if isinstance(content, list):
        return content
    if isinstance(output, dict) or hasattr(output, "type"):
        return [output]
    if isinstance(output, list):
        return list(output)
    return [str(output)]


def _output_data(output) -> tuple[str, list[tuple[bytes | None, bool]]]:
    texts, images = [], []
    for part in _parts(output):
        text = _part_text(part)
        if text:
            texts.append(text)
        url = _image_url(part) if not isinstance(part, str) else ""
        if not url and _part_kind(part) == "image":
            data = part.get("data") if isinstance(part, dict) else getattr(part, "data", None)
            mime = part.get("mimeType", "image/jpeg") if isinstance(part, dict) else getattr(part, "mimeType", "image/jpeg")
            if isinstance(data, str):
                url = f"data:{mime};base64,{data}"
        if url:
            payload = _decode_data_url(url)
            images.append((payload, payload is None))
    return _clean_text("\n".join(texts)), images


def _json_object(value) -> dict:
    if isinstance(value, dict):
        return value
    if isinstance(value, str):
        try:
            decoded = json.loads(value)
            return decoded if isinstance(decoded, dict) else {}
        except (ValueError, TypeError):
            pass
    return {}


def _pocket_arguments(value) -> dict:
    data = _json_object(value)
    result = {}
    for key in ("pan_deg", "tilt_deg", "resolution", "control", "value"):
        item = data.get(key)
        if isinstance(item, float) and not math.isfinite(item):
            item = str(item)
        if key in data and (item is None or isinstance(item, (str, bool, int, float))):
            result[key] = item[:128] if isinstance(item, str) else item
    return result


def _pocket_position(data) -> dict:
    data = data if isinstance(data, dict) else {}
    controls = data.get("controls") if isinstance(data.get("controls"), dict) else {}
    result = {}
    for key in ("pan_deg", "tilt_deg", "roll_deg", "zoom_ratio"):
        value = data.get(key)
        if value is None and isinstance(controls.get(key), dict):
            value = controls[key].get("value")
        if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
            result[key] = value
    return result


def _pocket_details(name: str, arguments=None, metadata=None) -> dict:
    args, data = _pocket_arguments(arguments), _json_object(metadata)
    target = _pocket_position(data.get("requested_position")) or _pocket_position(args)
    reported = _pocket_position(data.get("reported_position"))
    if name == "observe_pocket3_state":
        reported = _pocket_position(data)
    details = {"camera": "pocket3", "tool": name, "arguments": args,
               "requested_position": target, "reported_position": reported}
    for key in ("ok", "fresh", "error", "outcome", "physical_arrival_confirmed", "state_readback_confirmed",
                "issued_at_unix_ns", "state_confirmed_at_unix_ns", "control", "requested_value", "applied_value",
                "stage", "failure_stage", "waiting_axis", "wait_reason", "error_code"):
        value = data.get(key)
        if key in data and (value is None or isinstance(value, (str, bool, int, float))):
            if isinstance(value, float) and not math.isfinite(value):
                value = str(value)
            details[key] = value[:300] if isinstance(value, str) else value
    for key in ("angle_error_deg", "angle_tolerance_deg"):
        values = data.get(key)
        if isinstance(values, dict):
            details[key] = {
                axis: value if isinstance(value, (int, float)) and not isinstance(value, bool)
                and math.isfinite(value) and value >= 0 else None
                for axis, value in values.items() if axis in ("pan_deg", "tilt_deg")
            }
    pending = data.get("pending_streams")
    if isinstance(pending, list):
        details["pending_streams"] = list(dict.fromkeys(
            stream for stream in pending if isinstance(stream, str) and stream in _POCKET_STREAMS))
    resolution = args.get("resolution") or data.get("resolution")
    details["resolution"] = resolution if isinstance(resolution, str) else None
    order = data.get("image_stream_order")
    details["image_stream_order"] = [item for item in order if isinstance(item, str) and item in _POCKET_STREAMS] if isinstance(order, list) else []
    return details


def _initial_pocket_state(user_input) -> dict:
    # Read the untruncated input so long navigation history cannot hide it.
    inputs = user_input if isinstance(user_input, list) else [user_input]
    for item in reversed(inputs):
        text = _content_text(item.get("content")) if isinstance(item, dict) else str(item or "")
        if _POCKET_STATE_MARKER not in text:
            continue
        tail = text.rsplit(_POCKET_STATE_MARKER, 1)[1].lstrip()
        try:
            state, _ = json.JSONDecoder().raw_decode(tail)
        except (ValueError, TypeError):
            return {"error": "初始云台状态格式无效"}
        summary = _pocket_details("observe_pocket3_state", metadata=state)
        return {key: summary[key] for key in ("reported_position", "ok", "fresh", "error") if key in summary}
    return {}


def _position_text(position) -> str:
    position = position if isinstance(position, dict) else {}
    values = [f"{key.removesuffix('_deg')}={position[key]:g}°" for key in ("pan_deg", "tilt_deg", "roll_deg") if key in position]
    if "zoom_ratio" in position:
        values.append(f"zoom={position['zoom_ratio']:g}x")
    return " ".join(values) or "未提供"


def _pocket_diagnostic_text(details: dict) -> str:
    """Small display summary; the original metadata stays in the raw record."""
    labels = {
        "validation": "参数检查", "waiting_lock": "等待相机锁", "initial_state": "读取初始状态",
        "validate_targets": "检查目标角度", "control_pan": "下发水平转向", "confirm_pan": "水平转向确认",
        "control_tilt": "下发俯仰转向", "confirm_tilt": "俯仰转向确认", "settle": "双轴稳定确认",
        "read_images": "等待新图像", "verify_state": "取图后方向复核", "complete": "完成",
    }
    parts = []
    stage = details.get("failure_stage") or details.get("stage")
    if isinstance(stage, str) and stage:
        label = labels.get(stage)
        parts.append(("失败阶段：" if details.get("failure_stage") else "阶段：")
                     + (f"{label}({stage})" if label else stage))
    axis = details.get("waiting_axis")
    if axis in ("pan_deg", "tilt_deg"):
        parts.append("等待轴：" + axis)
    reason = details.get("wait_reason")
    if isinstance(reason, str) and reason:
        reasons = {
            "fresh_state": "等待新鲜状态", "fresh_post_command_state": "等待指令之后的新鲜状态",
            "control_response": "等待控制回执", "angle_tolerance": "等待角度进入容差窗口",
            "readback_stability": "等待回读稳定", "new_images": "等待转向后的新图",
            "image_state_verification": "等待取图后方向复核", "observation_lock": "等待相机锁",
        }
        label = reasons.get(reason)
        parts.append("等待原因：" + (f"{label}({reason})" if label else reason))
    errors = details.get("angle_error_deg") or {}
    tolerances = details.get("angle_tolerance_deg") or {}
    angles = []
    for axis in ("pan_deg", "tilt_deg"):
        if axis in errors or axis in tolerances:
            error, tolerance = errors.get(axis), tolerances.get(axis)
            angles.append(axis.removesuffix("_deg") + "="
                          + (f"{error:g}°" if error is not None else "未知") + "/"
                          + (f"±{tolerance:g}°" if tolerance is not None else "未知"))
    if angles:
        parts.append("角度误差/容差：" + " ".join(angles))
    pending = details.get("pending_streams")
    if pending:
        parts.append("待获取图流：" + ",".join(pending))
    return "；".join(parts)


def _pocket_log(summary: dict) -> str:
    operations = summary["operations"]
    rows = ["本轮已调用Pocket3图像" if summary["image_requested"] else "本轮未调用Pocket3图像"]
    initial = summary.get("initial_state") or {}
    if initial:
        rows.append("初始设备回读位置：" + _position_text(initial.get("reported_position"))
                    + f"；ok={initial.get('ok')} fresh={initial.get('fresh')}"
                    + ("；" + str(initial["error"]) if initial.get("error") else ""))
    for item in operations:
        name = item["tool"]
        label = "指定方向取图" if name == "observe_pocket3_at" else "直接读图" if name in _POCKET_IMAGE_NAMES else "云台控制" if name == "set_pocket3_control" else "查询云台状态"
        args = item["arguments"]
        text = f"{label} {name}"
        if name == "set_pocket3_control":
            text += f"；目标 {args.get('control')}={args.get('value')}"
        elif name == "observe_pocket3_at":
            text += f"；分辨率={item.get('resolution')}；目标位置 {_position_text(item.get('requested_position'))}"
        text += "；设备回读位置 " + _position_text(item.get("reported_position"))
        text += "；尚无返回" if item.get("pending") else f"；ok={item.get('ok')}"
        diagnosis = _pocket_diagnostic_text(item)
        if diagnosis:
            text += "；" + diagnosis
        if item.get("error"):
            text += "；" + str(item["error"])
        rows.append(text)
    if summary["image_requested"]:
        rows.append("位置为设备参考系回读；未独立确认物理到位，也未标定到机器人坐标系。")
    return "\n".join(rows)


def _label(name: str) -> str:
    for tool_name, label in IMAGE_SLOTS + OPTIONAL_IMAGE_SLOTS:
        if tool_name == name:
            return label
    return TEXT_LABELS.get(name, name)


def _items_of(result, error) -> list:
    if result is not None:
        return list(getattr(result, "new_items", []) or [])
    data = getattr(error, "run_data", None)
    if data is None:
        return []
    return list(getattr(data, "new_items", []) or [])


def _content_text(content) -> str:
    if isinstance(content, str):
        return content.strip()
    if isinstance(content, list):
        chunks = []
        for part in content:
            if isinstance(part, str):
                chunks.append(part)
            elif isinstance(part, dict) and part.get("text"):
                chunks.append(str(part.get("text")))
        return "\n".join(chunks).strip()
    if content is None:
        return ""
    return str(content)


def _prompt_text(value) -> str:
    """本轮送给模型的完整输入，保留换行。"""
    if isinstance(value, str):
        text = value.strip()
    elif isinstance(value, list):
        chunks = []
        for item in value:
            if isinstance(item, str):
                if item.strip():
                    chunks.append(item.strip())
                continue
            if isinstance(item, dict):
                role = str(item.get("role") or item.get("type") or "message")
                body = _content_text(item.get("content", ""))
                chunks.append(f"{role}: {body}".strip())
                continue
            chunks.append(str(item))
        text = "\n".join(chunk for chunk in chunks if chunk)
    else:
        text = "" if value is None else str(value).strip()
    if len(text) > 20000:
        text = text[:20000] + "…"
    return text


def build_frame(agent, user_input, result, error=None, calls: list[ToolTiming] | None = None, total_s: float | None = None) -> Frame:
    """从一次 Runner 结果里抽出可绘制的数据。不保留 Livox 观测内容。"""
    names: dict[str, str] = {}
    arguments: dict[str, str] = {}
    snaps: dict[str, ToolSnap] = {}
    sequence: list[str] = []
    call_names: list[str] = []
    skipped: set[str] = set()
    pocket_operations: dict[str, dict] = {}
    directed_attempts: dict[str, list[str]] = {}
    phone_prefetch = {}
    prefetched = prefetched_phone_from_input(user_input)
    if prefetched is not None:
        metadata, image_url = prefetched
        phone_prefetch = dict(metadata)
        image = _decode_data_url(image_url) if image_url else None
        snaps["observe_phone_image"] = ToolSnap(
            name="observe_phone_image", label=_label("observe_phone_image"),
            text=json.dumps(metadata, ensure_ascii=False), image=image, count=1,
            decode_error=bool(image_url and image is None), prefetched=True,
        )
        sequence.append("程序预取手机普通图")
    for item in _items_of(result, error):
        kind = getattr(item, "type", None)
        call = _call_id(item)
        if kind == "tool_call_item":
            name = _leaf(getattr(item, "tool_name", None) or "")
            if name:
                call_names.append(name)
            if _is_livox(name):
                skipped.add(call)
                continue
            names[call] = name
            arguments[call] = _arguments(item)
            if name in _POCKET_TOOLS:
                pocket_operations[call] = {**_pocket_details(name, arguments[call]), "call_id": call, "pending": True}
            if name == "observe_pocket3_at":
                resolution = _pocket_arguments(arguments[call]).get("resolution")
                for stream, alias in _POCKET_STREAMS.items():
                    if resolution in (stream, "both"):
                        directed_attempts.setdefault(alias, []).append(arguments[call])
            continue
        if kind != "tool_call_output_item" or call in skipped:
            continue
        name = names.get(call, "")
        if _is_livox(name):
            continue
        if not name:
            name = "tool"
        text, decoded_images = _output_data(getattr(item, "output", None))
        image: bytes | None = None
        decode_error = False
        for decoded, failed in decoded_images:
            decode_error = failed
            if decoded is not None:
                image = decoded
        if name in _POCKET_TOOLS:
            pocket_operations[call] = {**_pocket_details(name, arguments.get(call), text), "call_id": call, "pending": False}
        if name == "observe_pocket3_at":
            metadata = _json_object(text)
            order = metadata.get("image_stream_order")
            mapped = {}
            if (isinstance(order, list) and len(order) == len(decoded_images)
                    and all(isinstance(stream, str) and stream in _POCKET_STREAMS for stream in order)
                    and len(set(order)) == len(order)):
                mapped = dict(zip(order, decoded_images))
            requested = _pocket_arguments(arguments.get(call)).get("resolution")
            frames = metadata.get("frames") if isinstance(metadata.get("frames"), dict) else {}
            for stream, alias in _POCKET_STREAMS.items():
                if requested not in (stream, "both") and stream not in mapped:
                    continue
                frame_meta = frames.get(stream) if isinstance(frames.get(stream), dict) else {}
                frame_meta = {**frame_meta, **{key: metadata[key] for key in
                              ("requested_position", "reported_position", "physical_arrival_confirmed") if key in metadata}}
                frame_meta.setdefault("ok", bool(stream in mapped and mapped[stream][0] is not None))
                if metadata.get("error"):
                    frame_meta.setdefault("error", metadata["error"])
                current = snaps.get(alias)
                payload, failed = mapped.get(stream, (None, bool(decoded_images)))
                snaps[alias] = ToolSnap(name=alias, label=_label(alias), arguments=arguments.get(call, ""),
                                       text=json.dumps(frame_meta, ensure_ascii=False), image=payload,
                                       count=1 if current is None else current.count + 1, decode_error=failed)
            sequence.append(_label(name))
            continue
        current = snaps.get(name)
        snaps[name] = ToolSnap(
            name=name,
            label=_label(name),
            arguments=arguments.get(call, ""),
            text=text,
            image=image,
            count=1 if current is None or current.prefetched else current.count + 1,
            decode_error=decode_error,
        )
        sequence.append(_label(name))
    for name, label in IMAGE_SLOTS + OPTIONAL_IMAGE_SLOTS:
        # A requested tool can fail before yielding an output item. Keep that
        # distinct from not calling it, including truncated/failed Runner runs.
        requested = sum(value == name for value in call_names)
        requested += len(directed_attempts.get(name, []))
        timed = sum(_leaf(call.name) == name and call.kind != "model" for call in (calls or []))
        attempted = max(requested, timed)
        snap = snaps.get(name)
        if snap is None and attempted:
            pending_args = directed_attempts.get(name, [""])[-1]
            snap = ToolSnap(name=name, label=label, arguments=pending_args)
            snaps[name] = snap
        if snap is not None:
            # A program-prefetched frame is an input, not a model tool call.
            snap.call_count = attempted if snap.prefetched else max(attempted, snap.count)
            snap.pending_count = attempted if snap.prefetched else max(0, attempted - snap.count)
    images = {name: snaps[name] for name, _label_text in IMAGE_SLOTS + OPTIONAL_IMAGE_SLOTS if name in snaps}
    texts = []
    step = snaps.get("step")
    if step is None:
        step = ToolSnap(name="step", label="step")
    step_data = _json_object(step.text)
    if (step_data.get("ok") is True and step_data.get("accepted") is True
            and all(isinstance(step_data.get(axis), (int, float))
                    and not isinstance(step_data[axis], bool) and step_data[axis] == 0
                    for axis in ("lx", "ly", "rx"))):
        step.label = "step · 静止观察"
    texts.append(step)
    # A Pocket state lookup alone is not a request to photograph or move it.
    # The explicit per-round summary also covers failure/cancellation before a result.
    known_names = {operation["tool"] for operation in pocket_operations.values()}
    for timing in calls or []:
        name = _leaf(timing.name)
        if timing.kind != "model" and name in _POCKET_TOOLS and name not in known_names:
            pocket_operations["timing-" + name] = {**_pocket_details(name), "pending": True}
            known_names.add(name)
    pocket_summary = {
        "image_requested": any(item["tool"] in _POCKET_IMAGE_NAMES | {"observe_pocket3_at"}
                               for item in pocket_operations.values()),
        "initial_state": _initial_pocket_state(user_input),
        "operations": list(pocket_operations.values()),
    }
    texts.append(ToolSnap(name="pocket3_observation_log", label="Pocket 3 调用与位置",
                          text=_pocket_log(pocket_summary), count=1))
    for name, snap in snaps.items():
        if name in images or name == "step":
            continue
        texts.append(snap)
    model_text = ""
    if result is not None:
        final = getattr(result, "final_output", None)
        if final is not None:
            model_text = final if isinstance(final, str) else str(final)
    model_text = model_text.strip()
    if len(model_text) > 4000:
        model_text = model_text[:4000] + "…"
    error_text = "" if error is None else f"{type(error).__name__}: {error}".strip()
    kind = "nav" if str(getattr(agent, "name", "") or "") == "VLN Navigator" else "chat"
    measured = list(calls or [])
    if not measured:
        measured = [ToolTiming(name) for name in call_names]
    return Frame(
        kind=kind,
        prompt=_prompt_text(user_input),
        when=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        sequence=sequence,
        images=images,
        texts=texts,
        model_text=model_text,
        error=error_text,
        calls=measured,
        total_s=total_s,
        pocket3=pocket_summary,
        phone_prefetch=phone_prefetch,
    )


def panel_width() -> int:
    return (CANVAS_WIDTH - 2 * MARGIN - (IMAGE_COLUMNS - 1) * GAP) // IMAGE_COLUMNS


def image_slots(frame: Frame | None = None) -> tuple:
    # Keep the original four panels in place; show extra cameras only when used.
    extra = () if frame is None else tuple(slot for slot in OPTIONAL_IMAGE_SLOTS if slot[0] in frame.images)
    return IMAGE_SLOTS + extra


def image_grid_height(frame: Frame | None = None) -> int:
    rows = (len(image_slots(frame)) + IMAGE_COLUMNS - 1) // IMAGE_COLUMNS
    return rows * IMAGE_PANEL_HEIGHT + (rows - 1) * GAP


def _format_seconds(seconds: float) -> str:
    if seconds < 10:
        return f"{seconds:.3f}s"
    return f"{seconds:.2f}s"


def _panel_height(line_count: int, small_font, body_font) -> int:
    small_h = _line_height(small_font)
    body_h = _line_height(body_font)
    return small_h + max(1, line_count) * (body_h + 4) + 28


def _draw_panel(draw, y: int, title: str, lines: list[str], height: int, small_font, body_font) -> int:
    small_h = _line_height(small_font)
    body_h = _line_height(body_font)
    draw.rounded_rectangle((MARGIN, y, CANVAS_WIDTH - MARGIN, y + height - 8), radius=8, fill=PANEL, outline=BORDER)
    draw.text((MARGIN + 12, y + 8), title, font=small_font, fill=ACCENT)
    line_y = y + 8 + small_h + 6
    for line in lines:
        draw.text((MARGIN + 12, line_y), line, font=body_font, fill=TEXT)
        line_y += body_h + 4
    return y + height


def _prompt_lines(frame: Frame, font, width: int) -> list[str]:
    return _wrap(frame.prompt or "（无 prompt）", font, width, 100)


def _model_split(call: ToolTiming) -> str:
    if call.network_s is None or call.server_s is None:
        return ""
    label = "模型约" if call.estimate else "服务端"
    return f"（网络 {_format_seconds(call.network_s)}，{label} {_format_seconds(call.server_s)}）"


def _timing_rows(frame: Frame) -> list[str]:
    if not frame.calls:
        rows = ["这一轮没有调用"]
    else:
        rows = []
        for index, call in enumerate(frame.calls, start=1):
            if call.seconds is None:
                rows.append(f"{index}. {call.name}")
            else:
                detail = _model_split(call) if call.kind == "model" else ""
                rows.append(f"{index}. {call.name}  {_format_seconds(call.seconds)}{detail}")
        measured = [call for call in frame.calls if call.seconds is not None]
        model = [call.seconds for call in measured if call.kind == "model"]
        mcp = [call.seconds for call in measured if call.kind != "model"]
        split = [call for call in measured if call.kind == "model" and call.network_s is not None and call.server_s is not None]
        if model:
            summary = f"模型合计  {_format_seconds(sum(model))}"
            if split:
                label = "模型约" if any(call.estimate for call in split) else "服务端"
                summary += f"（网络 {_format_seconds(sum(call.network_s for call in split))}，{label} {_format_seconds(sum(call.server_s for call in split))}）"
            rows.append(summary)
        if mcp:
            rows.append(f"MCP 合计  {_format_seconds(sum(mcp))}")
        if frame.total_s is not None and measured:
            rest = frame.total_s - sum(call.seconds for call in measured)
            if model:
                if rest >= 0.05:
                    rows.append(f"间隔  {_format_seconds(rest)}")
                elif rest <= -0.05:
                    rows.append(f"并行重叠  {_format_seconds(-rest)}")
            elif rest >= -0.05:
                rows.append(f"其余（含模型）  {_format_seconds(max(0.0, rest))}")
    if frame.total_s is None:
        rows.append("本轮总耗时  未计时")
    else:
        rows.append(f"本轮总耗时  {_format_seconds(frame.total_s)}")
    return rows


def _mcp_lines(frame: Frame, font, width: int) -> list[str]:
    return _wrap("\n".join(_timing_rows(frame)), font, width, 48)


def _images_top(frame: Frame) -> int:
    body_font = _font(20)
    small_font = _font(16)
    text_width = CANVAS_WIDTH - 2 * MARGIN - 24
    prompt_h = _panel_height(len(_prompt_lines(frame, body_font, text_width)), small_font, body_font)
    call_h = _panel_height(len(_mcp_lines(frame, body_font, text_width)), small_font, body_font)
    return MARGIN + HEADER_HEIGHT + prompt_h + call_h


def image_content_box(slot: int, frame: Frame | None = None, *, images_top: int | None = None) -> tuple[int, int, int, int]:
    width = panel_width()
    row, column = divmod(slot, IMAGE_COLUMNS)
    left = MARGIN + column * (width + GAP)
    if images_top is None:
        images_top = _images_top(frame) if frame is not None else MARGIN + HEADER_HEIGHT
    top = images_top + row * (IMAGE_PANEL_HEIGHT + GAP)
    bottom = top + IMAGE_PANEL_HEIGHT
    return (left + 8, top + 68, left + width - 8, bottom - 56)


def _slot_title(label: str, snap: ToolSnap | None, calls: list[ToolTiming]) -> str:
    count = 0 if snap is None else max(snap.count, snap.call_count)
    title = label if count <= 1 else f"{label} ×{count}"
    if snap is None:
        return title
    times = [call.seconds for call in calls if call.kind != "model" and call.name == snap.name and call.seconds is not None]
    if not times:
        return title
    return title + "  " + ", ".join(_format_seconds(seconds) for seconds in times)


def _image_call_status(snap: ToolSnap | None) -> str:
    if snap is not None and snap.prefetched:
        if snap.image is not None:
            result = "程序预取 · 返回图像"
        elif snap.decode_error:
            result = "程序预取 · 图像解码失败"
        else:
            result = "程序预取 · 未获得图像"
        if snap.pending_count:
            result += f"（另有 {snap.pending_count} 次模型重读未返回）"
        return result
    if snap is None or max(snap.call_count, snap.count) == 0:
        return "本轮未调用"
    if snap.count == 0:
        return "本轮已调用 · 尚无返回"
    if snap.image is not None:
        result = "本轮已调用 · 返回图像"
    elif snap.decode_error:
        result = "本轮已调用 · 图像解码失败"
    else:
        result = "本轮已调用 · 未获得图像"
    if snap.pending_count:
        result += f"（另有 {snap.pending_count} 次未返回）"
    return result


def _image_dimensions(snap: ToolSnap | None) -> str:
    if snap is None:
        return ""
    try:
        metadata = json.loads(snap.text)
    except (ValueError, TypeError):
        metadata = {}
    if not isinstance(metadata, dict):
        metadata = {}
    parts = []
    width, height = metadata.get("width"), metadata.get("height")
    if width and height:
        parts.append(f"原图 {width}×{height}")
    if snap.image is not None and Image is not None:
        try:
            from io import BytesIO
            with Image.open(BytesIO(snap.image)) as picture:
                parts.append(f"返回图 {picture.width}×{picture.height}")
        except Exception:
            parts.append("返回图无法解码")
    return " · ".join(parts)


def _font(size: int):
    cached = _FONTS.get(size)
    if cached is not None:
        return cached
    face = _font_face()
    if face is None or ImageFont is None:
        font = ImageFont.load_default()
    else:
        path, index = face
        font = ImageFont.truetype(path, size, index=index)
    _FONTS[size] = font
    return font


def _font_face() -> tuple[str, int] | None:
    global _FONT_FACE
    if _FONT_FACE is not None:
        return _FONT_FACE
    candidates = (
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf",
    )
    for path in candidates:
        if not os.path.isfile(path):
            continue
        chosen = 0
        if path.endswith(".ttc"):
            for index in range(12):
                try:
                    font = ImageFont.truetype(path, 20, index=index)
                except Exception:
                    break
                family, style = font.getname()
                label = f"{family} {style}"
                if "CJK SC" in label and "Mono" not in label:
                    chosen = index
                    break
        _FONT_FACE = (path, chosen)
        return _FONT_FACE
    return None


def _text_width(font, text: str) -> float:
    if hasattr(font, "getlength"):
        return float(font.getlength(text))
    bbox = font.getbbox(text)
    return float(bbox[2] - bbox[0])


def _line_height(font) -> int:
    bbox = font.getbbox("国Ag")
    return max(1, bbox[3] - bbox[1])


def _ellipsize(text: str, font, width: int) -> str:
    text = " ".join(text.split())
    if _text_width(font, text) <= width:
        return text
    ellipsis = "…"
    while text and _text_width(font, text + ellipsis) > width:
        text = text[:-1]
    return (text + ellipsis) if text else ellipsis


def _wrap(text: str, font, width: int, limit: int) -> list[str]:
    lines: list[str] = []

    def append_line(line: str) -> bool:
        if len(lines) == limit:
            lines[-1] = _ellipsize(lines[-1] + "…", font, width)
            return False
        lines.append(line)
        return True

    for paragraph in text.splitlines() or [""]:
        if not paragraph:
            if not append_line(""):
                return lines
            continue
        current = ""
        for char in paragraph:
            trial = current + char
            if _text_width(font, trial) <= width:
                current = trial
                continue
            if current:
                if not append_line(current):
                    return lines
            current = char
        if current:
            if not append_line(current):
                return lines
    return lines


def _show(value) -> str:
    if isinstance(value, bool) or value is None:
        return json.dumps(value)
    if isinstance(value, float):
        return f"{value:.4g}"
    return str(value)


def _caption(snap: ToolSnap) -> str:
    if snap.count == 0:
        return ""
    try:
        data = json.loads(snap.text)
    except json.JSONDecodeError:
        data = None
    if isinstance(data, dict):
        parts = []
        if snap.name in _POCKET_IMAGE_NAMES:
            target, reported = data.get("requested_position"), data.get("reported_position")
            if target:
                parts.append("目标 " + _position_text(target))
            if reported:
                parts.append("回读 " + _position_text(reported))
        for key in _CAPTION_KEYS:
            if key in data and data[key] is not None:
                parts.append(f"{key}={_show(data[key])}")
        if parts:
            return "  ".join(parts)
    return snap.text


def _prefetch_caption(metadata: dict) -> str:
    if not metadata:
        return ""
    outcome = "成功" if metadata.get("ok") else "无可用图像"
    seconds = metadata.get("prefetch_seconds")
    duration = (f" · 耗时 {seconds:.3f}s（模型请求前）"
                if isinstance(seconds, (int, float)) and not isinstance(seconds, bool)
                and math.isfinite(seconds) and seconds >= 0 else "")
    return "程序预取" + outcome + duration


def _body(snap: ToolSnap) -> str:
    if snap.name == "pocket3_observation_log":
        return snap.text
    if snap.count == 0:
        return "未调用"
    rows = []
    if snap.arguments:
        rows.append("参数 " + snap.arguments)
    rows.append("返回 " + (snap.text or "无文本返回"))
    return "\n".join(rows)


def render_frame(frame: Frame):
    if Image is None:
        raise RuntimeError("pillow is not installed")
    title_font = _font(26)
    body_font = _font(20)
    small_font = _font(16)
    title_h = _line_height(title_font)
    body_h = _line_height(body_font)
    small_h = _line_height(small_font)
    text_width = CANVAS_WIDTH - 2 * MARGIN - 24
    prompt_lines = _prompt_lines(frame, body_font, text_width)
    call_lines = _mcp_lines(frame, body_font, text_width)
    prompt_h = _panel_height(len(prompt_lines), small_font, body_font)
    call_h = _panel_height(len(call_lines), small_font, body_font)
    images_top = MARGIN + HEADER_HEIGHT + prompt_h + call_h
    sections = []
    for snap in frame.texts:
        title = snap.label if snap.count <= 1 else f"{snap.label} ×{snap.count}"
        lines = _wrap(_body(snap), body_font, text_width, 32 if snap.name == "pocket3_observation_log" else 6)
        sections.append((title, lines, 18 + title_h + 8 + len(lines) * (body_h + 4) + 12))
    answer = frame.model_text or "（无文本回答）"
    answer_lines = _wrap(answer, body_font, text_width, 14)
    answer_h = 18 + title_h + 8 + len(answer_lines) * (body_h + 4) + 16
    error_h = (body_h + 20) if frame.error else 0
    height = (
        images_top + image_grid_height(frame) + GAP
        + sum(item[2] for item in sections) + answer_h + error_h + MARGIN
    )
    canvas = Image.new("RGB", (CANVAS_WIDTH, height), BG)
    draw = ImageDraw.Draw(canvas)
    y = MARGIN
    kind = "导航" if frame.kind == "nav" else "对话"
    draw.text((MARGIN, y), f"{kind}  #{frame.index:04d}", font=title_font, fill=ACCENT)
    total = "未计时" if frame.total_s is None else _format_seconds(frame.total_s)
    total_label = f"本轮总耗时 {total}"
    draw.text((CANVAS_WIDTH - MARGIN - int(_text_width(body_font, total_label)), y + 4), total_label, font=body_font, fill=ACCENT)
    stamp = frame.when
    draw.text((MARGIN, y + title_h + 6), stamp, font=small_font, fill=MUTED)
    y = MARGIN + HEADER_HEIGHT
    y = _draw_panel(draw, y, "完整 prompt", prompt_lines, prompt_h, small_font, body_font)
    y = _draw_panel(draw, y, "耗时", call_lines, call_h, small_font, body_font)

    for slot, (name, label) in enumerate(image_slots(frame)):
        snap = frame.images.get(name)
        width = panel_width()
        row, column = divmod(slot, IMAGE_COLUMNS)
        left = MARGIN + column * (width + GAP)
        top = images_top + row * (IMAGE_PANEL_HEIGHT + GAP)
        draw.rounded_rectangle((left, top, left + width, top + IMAGE_PANEL_HEIGHT), radius=8, fill=PANEL, outline=BORDER)
        shown = _slot_title(label, snap, frame.calls)
        draw.text((left + 10, top + 8), _ellipsize(shown, body_font, width - 20), font=body_font, fill=ACCENT)
        status = _image_call_status(snap)
        called = snap is not None and max(snap.call_count, snap.count) > 0
        draw.text((left + 10, top + 37), _ellipsize(name + " · " + status, small_font, width - 20), font=small_font, fill=ACCENT if called else MUTED)
        box = image_content_box(slot, frame, images_top=images_top)
        draw.rectangle(box, fill=PLACEHOLDER)
        if not called:
            _centered(draw, box, "本轮未调用", body_font, MUTED)
        elif snap.count == 0:
            _centered(draw, box, "已调用，尚无返回", body_font, WARN)
        elif snap.image is None:
            _centered(draw, box, "解码失败" if snap.decode_error else "无图像", small_font, WARN if snap.decode_error else MUTED)
        else:
            _paste(canvas, box, snap.image, draw, small_font)
        caption = "" if snap is None else _caption(snap)
        if name == "observe_phone_image" and frame.phone_prefetch:
            caption = _prefetch_caption(frame.phone_prefetch) + "；" + caption
        dimensions = _image_dimensions(snap)
        if dimensions:
            draw.text((left + 10, top + IMAGE_PANEL_HEIGHT - 47), _ellipsize(dimensions, small_font, width - 20), font=small_font, fill=TEXT)
        if caption:
            draw.text((left + 10, top + IMAGE_PANEL_HEIGHT - 28), _ellipsize(caption, small_font, width - 20), font=small_font, fill=TEXT)

    y = images_top + image_grid_height(frame) + GAP
    if frame.error:
        draw.text((MARGIN, y), _ellipsize(frame.error, body_font, CANVAS_WIDTH - 2 * MARGIN), font=body_font, fill=WARN)
        y += error_h
    for title, lines, block_h in sections:
        draw.rounded_rectangle((MARGIN, y, CANVAS_WIDTH - MARGIN, y + block_h - 8), radius=8, fill=PANEL, outline=BORDER)
        draw.text((MARGIN + 12, y + 8), title, font=small_font, fill=ACCENT)
        line_y = y + 18 + title_h
        for line in lines:
            draw.text((MARGIN + 12, line_y), line, font=body_font, fill=TEXT)
            line_y += body_h + 4
        y += block_h
    draw.rounded_rectangle((MARGIN, y, CANVAS_WIDTH - MARGIN, y + answer_h - 8), radius=8, fill=PANEL, outline=BORDER)
    draw.text((MARGIN + 12, y + 8), "模型回答", font=small_font, fill=ACCENT)
    line_y = y + 18 + small_h
    for line in answer_lines:
        draw.text((MARGIN + 12, line_y), line, font=body_font, fill=TEXT)
        line_y += body_h + 4
    return canvas


def _centered(draw, box, text, font, fill) -> None:
    x0, y0, x1, y1 = box
    draw.text(((x0 + x1) / 2, (y0 + y1) / 2), text, font=font, fill=fill, anchor="mm")


def _paste(canvas, box, payload: bytes, draw, font) -> None:
    x0, y0, x1, y1 = box
    try:
        from io import BytesIO
        with Image.open(BytesIO(payload)) as src:
            image = src.convert("RGB")
    except Exception:
        _centered(draw, box, "解码失败", font, WARN)
        return
    box_w = max(1, x1 - x0)
    box_h = max(1, y1 - y0)
    scale = min(box_w / image.width, box_h / image.height)
    resample = Image.Resampling.NEAREST if scale >= 1 else Image.Resampling.LANCZOS
    width = max(1, min(box_w, int(round(image.width * scale))))
    height = max(1, min(box_h, int(round(image.height * scale))))
    resized = image.resize((width, height), resample)
    canvas.paste(resized, (x0 + (box_w - width) // 2, y0 + (box_h - height) // 2))


def _autonomous_preview(value) -> str:
    """Display-only text; the unmodified source remains in MemoryStore."""
    if isinstance(value, str):
        return "[图片资产]" if value.startswith("data:image/") else value
    if isinstance(value, list):
        return "\n".join(filter(None, (_autonomous_preview(item) for item in value)))
    if isinstance(value, dict):
        if value.get("type") in {"image", "input_image"} or "image_url" in value:
            return "[图片资产，按原始记录读取]"
        if "content" in value:
            return _autonomous_preview(value["content"])
        if "text" in value:
            return str(value["text"])
        return json.dumps(value, ensure_ascii=False, default=str)
    return "" if value is None else str(value)


def _autonomous_record_output(store, record_id: str):
    if store is None or not record_id:
        return None
    try:
        record = store.get_record(record_id)
    except (OSError, KeyError, ValueError, TypeError):
        return None
    if not isinstance(record, dict):
        return None
    return record.get("content", record.get("payload", record))


def _autonomous_image_parts(output, store) -> list[tuple[bytes | None, dict]]:
    """Read native MCP pictures or lossless archive references in content order."""
    found = []

    def visit(value):
        if isinstance(value, list):
            for item in value:
                visit(item)
            return
        if not isinstance(value, dict):
            dumped = getattr(value, "model_dump", None)
            if callable(dumped):
                visit(dumped())
            return
        reference = next((value.get(key) for key in
                          ("image_id", "asset_id", "image_ref", "$image", "$asset")
                          if isinstance(value.get(key), str)), None)
        if reference and store is not None:
            try:
                metadata, payload = store.get_image(reference)
                found.append((payload, {**(metadata if isinstance(metadata, dict) else {}),
                                        "image_id": reference}))
            except (OSError, KeyError, ValueError, TypeError):
                found.append((None, {"image_id": reference, "error": "历史图片资产无法读取"}))
            return
        url = _image_url(value)
        if not url and value.get("type") == "image" and isinstance(value.get("data"), str):
            url = "data:" + str(value.get("mimeType", "image/jpeg")) + ";base64," + value["data"]
        if url:
            found.append((_decode_data_url(url), {}))
            return
        # Archive packing preserves the original MCP envelope: an image ref
        # can replace only its data/image_url leaf rather than the whole part.
        for key in ("content", "images", "assets", "data", "image_url"):
            if key in value:
                visit(value[key])

    parts = _parts(output)
    for part in parts:
        visit(part)
    return found


def _autonomous_call(raw: dict, store) -> AutonomousCall:
    name = _leaf(str(raw.get("name") or raw.get("tool_name") or "tool"))
    arguments = _json_object(raw.get("arguments"))
    record_id = str(raw.get("record_id") or "")
    result_id = str(raw.get("result_record_id") or "")
    output = raw.get("output")
    if output is None:
        output = _autonomous_record_output(store, result_id)
    text, _ = _output_data(output)
    metadata = _json_object(text)
    call_id = str(raw.get("call_id") or record_id or "unknown")
    batch = raw.get("batch", 0)
    batch = batch if isinstance(batch, int) and not isinstance(batch, bool) else 0
    call = AutonomousCall(call_id, name, arguments, batch, record_id, result_id, text)
    if name == "memory_read" and metadata.get("kind") == "reference_description":
        call.label = "参考图说明"
    number = raw.get("model_request")
    call.model_request = number if isinstance(number, int) and not isinstance(number, bool) and number > 0 else None
    seconds = raw.get("seconds")
    call.seconds = seconds if isinstance(seconds, (int, float)) and not isinstance(seconds, bool) and math.isfinite(seconds) and seconds >= 0 else None
    history = "history" in name or name.startswith("memory_") or "memory" in name
    pictures = _autonomous_image_parts(output, store)
    order = metadata.get("image_stream_order")
    valid_order = (isinstance(order, list) and len(order) == len(pictures)
                   and all(stream in ("low", "hd") for stream in order)
                   and len(set(order)) == len(order))
    for index, (payload, asset_metadata) in enumerate(pictures):
        stream = order[index] if valid_order else None
        if name == "observe_pocket3_at" and stream is None:
            resolution = arguments.get("resolution")
            stream = resolution if resolution in ("low", "hd") and len(pictures) == 1 else None
        source = _POCKET_STREAMS.get(stream, name) if name == "observe_pocket3_at" else name
        label = _label(source)
        if name == "observe_pocket3_at" and stream is None:
            # Never silently put a both-image response into the wrong stream.
            source, label = f"{name}:{index}", "Pocket 3 图像（通道未标明）"
        frames = metadata.get("frames")
        per_image = frames.get(stream, {}) if stream and isinstance(frames, dict) else {}
        per_image = per_image if isinstance(per_image, dict) else {}
        if not history and metadata.get("historical") is not True:
            # Loading a camera result from its archive does not turn the original
            # camera call into a model-requested historical-memory lookup.
            asset_metadata = {key: value for key, value in asset_metadata.items()
                              if key not in {"historical", "fresh"}}
        info = {**metadata, **per_image, **asset_metadata}
        reference = info.get("role") == "task_reference"
        image_history = (history or info.get("historical") is True) and not reference
        if reference:
            reference_id = str(info.get("reference_id") or info.get("image_id") or arguments.get("image_id") or index)
            source = "task_reference:" + reference_id
            label = "任务参考图" + (" · " + str(info["name"]) if info.get("name") else "")
            info.update(fresh=False, historical=False)
            call.label = "任务参考图"
        elif image_history:
            original_source = str(info.get("source_stream") or info.get("source_tool")
                                  or info.get("source") or info.get("sensor") or source)
            source = "history:" + original_source
            known_sources = {item[0] for item in IMAGE_SLOTS + OPTIONAL_IMAGE_SLOTS}
            label = ("历史 · " + _label(original_source) if original_source in known_sources
                     else "手机历史图" if name == "observe_phone_history" else "历史图片")
            info.setdefault("original_cycle", info.get("source_cycle", info.get("cycle", arguments.get("cycle"))))
            if "stamp_ns" not in info and "timestamp_ns" in info:
                info["stamp_ns"] = info["timestamp_ns"]
        label = image_source_title(info, payload, name if name == "observe_pocket3_at" and stream is None else source)
        if image_history:
            label = "历史 · " + label
        call.images.append(AutonomousImage(
            key=f"{batch}:{call_id}:{index}", source=source, label=label,
            image=payload, metadata=info, history=image_history, record_id=result_id or record_id,
        ))
    return call


def _snapshot_image_requests(context, store):
    """Freeze exact per-request versions and bytes before the memory DB closes."""
    snapshots, assets = [], {}
    for request in getattr(context, "image_requests", []) or []:
        if not isinstance(request, dict):
            continue
        snapshot = copy.deepcopy({key: value for key, value in request.items() if key != "images"})
        snapshot["images"] = []
        for raw in request.get("images", []) or []:
            if not isinstance(raw, dict):
                continue
            image = copy.deepcopy({key: value for key, value in raw.items() if key != "image"})
            image_id = image.get("image_id")
            payload = raw.get("image")
            if isinstance(payload, (bytes, bytearray, memoryview)):
                payload = bytes(payload)
                if isinstance(image_id, str):
                    assets.setdefault(image_id, payload)
            elif isinstance(image_id, str) and image_id in assets:
                payload = assets[image_id]
            elif isinstance(image_id, str) and image_id and store is not None:
                try:
                    original_metadata, payload = store.get_image(image_id)
                    image["metadata"] = enrich_image_metadata(image.get("metadata"), original_metadata)
                    assets[image_id] = payload
                except (OSError, KeyError, ValueError, TypeError) as exc:
                    payload = None
                    image["display_error"] = "入模图片资产无法读取：" + type(exc).__name__
            else:
                payload = None
            image["image"] = payload
            snapshot["images"].append(image)
        snapshots.append(snapshot)
    return snapshots


def build_autonomous_frame(context, result=None, error=None, calls=None, total_s=None) -> AutonomousFrame:
    """Construct a UI snapshot without modifying or depending on archive writes."""
    store = getattr(context, "store", None)
    raw_calls = getattr(context, "batch_calls", []) or []
    parsed = [_autonomous_call(raw, store) for raw in raw_calls if isinstance(raw, dict)]
    counts, latest = {}, {}
    for call in parsed:
        for picture in call.images:
            counts[picture.source] = counts.get(picture.source, 0) + 1
            latest[picture.source] = picture
    # Keep every picture in the call list; only overview uses the last by source.
    overview = [AutonomousImage(**{**vars(picture), "count": counts[source]})
                for source, picture in latest.items()]
    prompt_ids = list(getattr(context, "prompt_record_ids", []) or [])
    model_ids = list(getattr(context, "model_record_ids", []) or [])
    model_records = {}
    for record_id in prompt_ids + model_ids:
        try:
            record = store.get_record(record_id) if store is not None else {}
            content = record.get("content", {})
            number = content.get("model_request") if isinstance(content, dict) else None
            if isinstance(number, int) and not isinstance(number, bool):
                model_records.setdefault(number, []).append(record_id)
        except (OSError, KeyError, ValueError, TypeError):
            pass
    timings = list(calls or [])
    raw_by_id = {call.call_id: call for call in parsed}
    model_batches = {call.model_request: call.batch for call in parsed
                     if call.model_request is not None and call.batch > 0}
    for timing in timings:
        call = raw_by_id.get(timing.call_id)
        if call is not None:
            timing.batch = call.batch
            timing.model_request = call.model_request or timing.model_request
        if timing.kind == "model" and timing.model_request in model_batches:
            timing.batch = model_batches[timing.model_request]
    raw_ids = prompt_ids + model_ids
    for call in parsed:
        raw_ids.extend(record_id for record_id in (call.record_id, call.result_record_id) if record_id)
    final_id = getattr(context, "final_record_id", None)
    if final_id:
        raw_ids.append(str(final_id))
    terminal = getattr(context, "terminal_result", None)
    if not isinstance(terminal, dict):
        terminal = {}
    step_calls = [call for call in parsed if call.name == "step"]
    if step_calls:
        step = step_calls[-1]
        terminal = {"step_arguments": step.arguments, "step_receipt": _json_object(step.text), **terminal}
    if getattr(context, "motion_backend", "direct") == "lidar" and store is not None:
        terminal = dict(terminal)
        events = []
        for kind in ("navigation_status", "api_reconnect", "goal_reconciliation"):
            try:
                records = store.list_records(kind=kind, cycle=context.cycle, limit=100)["records"]
                for row in records:
                    raw_ids.append(row["record_id"])
                    events.append({"kind": kind, "record_id": row["record_id"],
                                   "content": store.get_record(row["record_id"])["content"]})
            except (OSError, KeyError, TypeError, ValueError):
                pass
        terminal["navigation_events"] = events
    if not terminal:
        final_text = getattr(result, "final_output", "") if result is not None else ""
        terminal = {"output": final_text} if final_text else {"status": "本轮没有已记录的执行回执"}
    model_count = (terminal.get("model_requests") or getattr(context, "model_requests", 0)
                   or len(model_ids) or sum(getattr(call, "kind", "") == "model" for call in (calls or [])))
    image_requests = _snapshot_image_requests(context, store)
    for request in image_requests:
        raw_ids.extend(request.get(key) for key in ("manifest_record_id", "response_record_id") if request.get(key))
        raw_ids.extend(request.get("annotation_record_ids", []) or [])
    prompt = _autonomous_preview(getattr(context, "initial_input", []))
    if getattr(context, "goal", None):
        prompt = "用户任务：" + str(context.goal) + "\n" + prompt
    frame = AutonomousFrame(
        index=int(getattr(context, "cycle", 1)), when=datetime.now().isoformat(timespec="seconds"),
        prompt=prompt, batch_calls=parsed,
        images=overview, batches_used=int(getattr(context, "batches_used", 0)), model_count=model_count,
        raw_record_ids=list(dict.fromkeys(str(record_id) for record_id in raw_ids if record_id)),
        terminal=terminal, error="" if error is None else type(error).__name__ + ": " + str(error),
        total_s=total_s, cycle=int(getattr(context, "cycle", 1)),
        task_id=str(getattr(store, "task_id", "") or ""),
        calls=timings, batch_limit=int(getattr(context, "batch_limit", INFORMATION_BATCH_LIMIT)),
        goal=str(getattr(context, "goal", "") or ""), model_records=model_records,
        image_requests=image_requests,
    )
    try:
        frame.goal_visual = prepare_goal_visual(frame, store)
    except Exception as exc:
        frame.goal_visual = {"image": None, "details": {}, "error": type(exc).__name__+": "+str(exc)}
    return frame


def autonomous_image_caption(picture: AutonomousImage) -> str:
    info = picture.metadata
    captions = []
    if info.get("role") == "task_reference":
        captions.append("用户任务参考图，非实时传感器观测")
        for key, label in (("reference_id", "参考编号"), ("source_path", "源文件"),
                           ("source_request_id", "所属输入"), ("imported_at_unix_ns", "导入时间")):
            if info.get(key) is not None:
                captions.append(label + "=" + str(info[key]))
    elif picture.history:
        cycle = info.get("original_cycle", info.get("source_cycle", info.get("cycle")))
        captions.append(f"历史 · 原第 {cycle} 轮" if cycle is not None else "历史 · 原轮次未知")
        stamp = info.get("stamp_ns") or info.get("original_stamp_ns")
        if stamp is not None:
            captions.append("原图时间=" + str(stamp))
        elif info.get("created_at_ns") is not None:
            captions.append("原归档时间=" + str(info["created_at_ns"]))
        else:
            captions.append("原图时间未知")
    elif info.get("stamp_ns") is not None:
        captions.append("stamp_ns=" + str(info["stamp_ns"]))
    if info.get("requested_position"):
        captions.append("目标 " + _position_text(info["requested_position"]))
    if info.get("reported_position"):
        captions.append("回读 " + _position_text(info["reported_position"]))
    for key in ("ok", "age_ms", "error"):
        if key in info:
            captions.append(f"{key}={_show(info[key])}")
    if picture.record_id:
        captions.append("原始记录 " + picture.record_id)
    return "；".join(captions)


def autonomous_image_box(index: int, top: int) -> tuple[int, int, int, int]:
    width = panel_width()
    row, column = divmod(index, IMAGE_COLUMNS)
    left = MARGIN + column * (width + GAP)
    y = top + row * (IMAGE_PANEL_HEIGHT + GAP)
    return left + 8, y + 60, left + width - 8, y + IMAGE_PANEL_HEIGHT - 80


def _scope_timings(frame, batch_calls=None):
    if batch_calls is None:
        return list(frame.calls)
    ids = {call.call_id for call in batch_calls}
    models = {call.model_request for call in batch_calls if call.model_request is not None}
    return [item for item in frame.calls if (item.kind == "model" and item.model_request in models)
            or (item.kind != "model" and item.call_id in ids)]


def _timing_window(calls):
    intervals = [(item.started_s, item.ended_s) for item in calls
                 if item.started_s is not None and item.ended_s is not None]
    return max(end for _, end in intervals) - min(start for start, _ in intervals) if intervals else None


def _autonomous_timing_rows(frame, batch_calls=None):
    calls = _scope_timings(frame, batch_calls)
    rows = []
    for item in calls:
        stamp = (item.started_at.rsplit("T", 1)[-1] + " → " + item.ended_at.rsplit("T", 1)[-1]
                 if item.started_at and item.ended_at else "绝对时间未记录")
        offsets = (f" · +{item.started_s:.3f}～+{item.ended_s:.3f}s"
                   if item.started_s is not None and item.ended_s is not None else "")
        split_missing = item.kind == "model" and (item.network_s is None or item.server_s is None)
        rows.append(f"{item.name}  {stamp}{offsets} · "
                    + (_format_seconds(item.seconds) if item.seconds is not None else "耗时未记录")
                    + (" · 网络/服务端未测得" if split_missing else ""))
        if item.kind == "model":
            phases = item.phases or {}
            if item.network_s is not None and item.server_s is not None:
                label = "RTT估算" if item.estimate else "服务端报告"
                rows.append(f"  {label}：网络/传输 {_format_seconds(item.network_s)}；服务端等待与处理 {_format_seconds(item.server_s)}")
            else:
                rows.append("  网络与服务端拆分未测得；请求耗时不能等同于纯推理耗时。")
            if phases.get("http_attempts"):
                rows.append(f"  HTTP传输 {phases['http_attempts']} 次；"
                            + "；".join(label + " " + (_format_seconds(phases[key]) if phases.get(key) is not None else "未测得")
                                       for key, label in (("connect_s", "连接/TLS"), ("upload_s", "发送"),
                                                          ("response_wait_s", "等待响应头"), ("download_s", "接收"))))
                if phases.get("truncated"):
                    rows.append("  HTTP记录不完整，仅保留最近传输；不能据此拆分整次请求。")
                if phases["http_attempts"] > 1:
                    for number, attempt in enumerate(phases.get("attempts", []), 1):
                        duration = attempt.get("duration_s")
                        rows.append(f"    HTTP #{number} " + (_format_seconds(duration) if duration is not None else "未测得")
                                    + ("；异常=" + str(attempt["error"]) if attempt.get("error") else "")
                                    + ("；状态=" + str(attempt["status_code"]) if attempt.get("status_code") else ""))
            if item.unattributed_s is not None and item.unattributed_s >= .001:
                rows.append("  未归因时间 " + _format_seconds(item.unattributed_s)
                            + "（可含本地处理、重试退避或未测阶段，不补入服务端）")
    if not calls:
        rows.append("本批计时关联未记录" if batch_calls is not None else "本轮逐阶段计时未记录")
    models = [item.seconds for item in calls if item.kind == "model" and item.seconds is not None]
    tools = [item for item in calls if item.kind != "model"]
    if models:
        rows.append("模型请求累计 " + _format_seconds(sum(models)))
    if tools:
        rows.append("工具累计 " + _format_seconds(sum(item.seconds for item in tools if item.seconds is not None)))
    if batch_calls is not None:
        elapsed, acquisition = _timing_window(calls), _timing_window(tools)
        rows.append("批次历时（含触发模型） " + (_format_seconds(elapsed) if elapsed is not None else "未记录"))
        rows.append("取数历时（并行按墙钟） " + (_format_seconds(acquisition) if acquisition is not None else "未记录"))
    else:
        rows.append("本轮总耗时 " + (_format_seconds(frame.total_s) if frame.total_s is not None else "未计时"))
    rows.append("服务端报告或RTT估算均不等于纯推理；等待响应头包含网络、服务端等待与处理。")
    return rows


def _autonomous_sections(frame, batch_calls=None):
    selected = frame.batch_calls if batch_calls is None else batch_calls
    info = (f"自主获取 {frame.batches_used}/{frame.batch_limit} 批 · 模型请求 {frame.model_count} 次"
            + (f" · 本轮 {_format_seconds(frame.total_s)}" if frame.total_s is not None else ""))
    if batch_calls is not None:
        batch = next((call.batch for call in selected), 0)
        numbers = sorted({call.model_request for call in selected if call.model_request is not None})
        info = (f"本批：第 {batch}/{frame.batch_limit} 批 · 信息工具 {len(selected)} 次 · 触发模型："
                + ("、".join(f"模型 #{number}" for number in numbers) if numbers else "未记录"))
    sources = "、".join(dict.fromkeys(call.label or _label(call.name) for call in selected
                                    if call.name not in {"set_lidar_goal", "step", "finish_navigation", "answer_user"}))
    sequence = " → ".join((f"第{call.batch}批:" if call.batch > 0 else "") + (call.label or _label(call.name))
                          for call in selected)
    preview = frame.prompt if batch_calls is None else ("用户任务：" + frame.goal if frame.goal else "本页仅显示本批信息获取")
    sections = [("输入与执行概览", info + "\n输入来源：" + ("初始请求" if batch_calls is None else "本批")
                 + (" + " + sources if sources else "；未追加观测")
                 + "；不自动预取普通图。\n实际调用：" + (sequence or "无") + "\n" + preview)]
    sections.append(("整轮耗时明细" if batch_calls is None else "本批耗时明细",
                     "\n".join(_autonomous_timing_rows(frame, batch_calls))))
    if batch_calls is None and frame.image_requests:
        rows = ["按实际提交给模型的图片计数；工具返回图片不等于图片已送入模型，详见每次请求页。"]
        for index, request in enumerate(frame.image_requests, 1):
            images = request.get("images", [])
            added = sum(image.get("origin") == "new" for image in images)
            reused = sum(image.get("origin") == "reused" for image in images)
            ready = sum(image.get("annotation_status") == "ready" for image in images)
            rows.append(f"模型 #{request.get('model_request', index)}：输入 {len(images)} 图，新增 {added}、复用 {reused}，"
                        f"有效总结 {ready}；状态 {request.get('status', '未提供')}；"
                        f"nav_{frame.index:04d}_request_{index:02d}.png")
        sections.append(("实际入模图片与请求详情", "\n".join(rows)))
    if batch_calls is not None:
        for call in batch_calls:
            args = json.dumps(call.arguments, ensure_ascii=False, default=str)
            diagnosis = (_pocket_diagnostic_text(_pocket_details(call.name, call.arguments, call.text))
                         if call.name == "observe_pocket3_at" else "")
            sections.append((f"{call.label or _label(call.name)} · call_id={call.call_id}",
                             "原始记录 " + (call.result_record_id or call.record_id or "未提供")
                             + "\n参数 " + args + ("\n云台诊断 " + diagnosis if diagnosis else "")
                             + "\n返回预览 " + (call.text or "尚无返回")))
        record_ids = [record_id for call in selected for record_id in (call.record_id, call.result_record_id) if record_id]
        for number in {call.model_request for call in selected if call.model_request is not None}:
            record_ids.extend(frame.model_records.get(number, []))
        sections.append(("本批原文与图片记录", "；".join(dict.fromkeys(record_ids)) or "未提供记录编号"))
        return sections
    terminal = frame.terminal
    arguments = terminal.get("arguments") or terminal.get("step_arguments") or {}
    receipt = terminal.get("receipt") or terminal.get("step_receipt") or {}
    receipt = receipt if isinstance(receipt, dict) else {"result": receipt}
    reason = terminal.get("reason") or (arguments.get("reason") if isinstance(arguments, dict) else "") or ""
    decision = ["结束方式：" + str(terminal.get("kind") or ("step" if "step_arguments" in terminal else "模型结果")),
                "原因：" + str(reason),
                "执行状态：" + "；".join(f"{key}={_show(receipt[key])}" for key in ("ok", "accepted", "answered", "error") if key in receipt),
                "指令参数：" + json.dumps(arguments, ensure_ascii=False, default=str),
                "执行回执：" + json.dumps(receipt, ensure_ascii=False, default=str)]
    if terminal.get("output") or terminal.get("status"):
        decision.append(str(terminal.get("output") or terminal.get("status")))
    if terminal.get("kind") == "answer":
        answer = (arguments.get("answer") or arguments.get("text") or arguments.get("content")
                  or receipt.get("answer") or receipt.get("text") or terminal.get("answer") or "")
        decision = [decision[0], decision[2], "回答正文：", str(answer)]
    sections.append(("本轮决策与执行结果", "\n".join(decision)))
    if frame.goal_visual:
        details = frame.goal_visual.get("details", {})
        note = ["本轮模型目标：x="+str(details.get("x"))+"，y="+str(details.get("y"))+" m；编号="+str(details.get("goal_id")),
                f"派生标注图见本页和 nav_{frame.index:04d}_goal.png；不属于原始入模图片。",
                str(details.get("basemap_note", "")),
                "底图采样至目标受理间隔："+str(details.get("observation_to_accept_s", "未记录"))+" 秒。",
                "受理不等于开始执行或已到达；虚线连接取图时位置与本轮目标，不是雷达规划路径。"]
        if frame.goal_visual.get("error"):
            note.append("目标图绘制问题："+frame.goal_visual["error"])
        sections.append(("本轮目标图说明", "\n".join(note)))
    if terminal.get("navigation_events"):
        sections.append(("雷达状态、目标核实与重连", json.dumps(terminal["navigation_events"], ensure_ascii=False, indent=2)))
    if frame.error:
        sections.append(("本轮错误", frame.error))
    sections.append(("完整原文与图片记录", "；".join(frame.raw_record_ids) or "未提供记录编号"))
    return sections


def _goal_panel_height(frame):
    visual = frame.goal_visual or {}
    if not visual.get("image") or Image is None:
        return 0
    try:
        with Image.open(io.BytesIO(visual["image"])) as image:
            scaled = image.height * (CANVAS_WIDTH-2*MARGIN-24) / image.width
        return 190 + int(min(1000, max(560, scaled)))
    except Exception:
        return 0


def _draw_goal_panel(canvas, frame, top, height):
    draw = ImageDraw.Draw(canvas)
    visual, details = frame.goal_visual, frame.goal_visual.get("details", {})
    draw.rounded_rectangle((MARGIN, top, CANVAS_WIDTH-MARGIN, top+height), radius=8, fill=PANEL, outline=BORDER)
    title = "本轮规划目标 · ({}, {}) m · 已受理，执行另看雷达状态".format(details.get("x"), details.get("y"))
    draw.text((MARGIN+12, top+10), title, font=_font(24), fill=(255, 92, 199))
    text = str(details.get("basemap_note", "决策后日志标注，不属于原始入模图片"))
    draw.text((MARGIN+12, top+48), _ellipsize(text, _font(18), CANVAS_WIDTH-2*MARGIN-24), font=_font(18), fill=MUTED)
    box = (MARGIN+12, top+80, CANVAS_WIDTH-MARGIN-12, top+height-102)
    _paste(canvas, box, visual["image"], draw, _font(18))
    timing = []
    for key, label in (("model_api_s", "目标决策的模型API请求"), ("goal_submission_s", "目标提交至受理回执"),
                       ("observation_to_accept_s", "底图采样至目标受理")):
        if isinstance(details.get(key), (int, float)):
            timing.append(label+f" {details[key]:.3f}s")
    lines = ["；".join(timing) or "时间信息见本轮耗时明细。",
             "紫红色为模型目标；虚线连接取图时位置与目标，只表示意图，不是规划路径。",
             "目标编号："+str(details.get("goal_id"))]
    for index, line in enumerate(lines):
        draw.text((MARGIN+12, top+height-84+index*25), _ellipsize(line, _font(18), CANVAS_WIDTH-2*MARGIN-24),
                  font=_font(18), fill=TEXT if index == 0 else MUTED)


def render_goal_summary_frame(frame):
    if Image is None:
        raise RuntimeError("Pillow is unavailable")
    if frame.goal_visual and frame.goal_visual.get("prepared"):
        frame.goal_visual = render_prepared_goal_visual(frame.goal_visual, _font(20))
    panel_height = _goal_panel_height(frame)
    canvas = Image.new("RGB", (CANVAS_WIDTH, MARGIN+HEADER_HEIGHT+panel_height+MARGIN), BG)
    draw = ImageDraw.Draw(canvas)
    draw.text((MARGIN, MARGIN), f"任务第 {frame.cycle or frame.index} 轮 · 最终规划目标图", font=_font(30), fill=TEXT)
    draw.text((MARGIN, MARGIN+45), frame.when+" · 仅用于日志解释，不是模型原始输入", font=_font(18), fill=MUTED)
    if panel_height:
        _draw_goal_panel(canvas, frame, MARGIN+HEADER_HEIGHT, panel_height)
    return canvas


def render_autonomous_frame(frame: AutonomousFrame, *, pictures=None, batch=None, page=1, pages=1):
    """The familiar dark two-column style, driven by actual calls rather than slots."""
    if Image is None:
        raise RuntimeError("Pillow is unavailable")
    if batch is None and frame.goal_visual and frame.goal_visual.get("prepared"):
        frame.goal_visual = render_prepared_goal_visual(frame.goal_visual, _font(20))
    if pictures is None:
        pictures = (frame.images if batch is None else
                    [picture for call in frame.batch_calls if call.batch == batch for picture in call.images])
    body_font, small_font = _font(22), _font(18)
    width = CANVAS_WIDTH - 2 * MARGIN - 24
    batch_calls = None if batch is None else [call for call in frame.batch_calls if call.batch == batch]
    sections = _autonomous_sections(frame, batch_calls)
    laid_out = []
    for title, text in sections:
        maximum = max(64, len(text.splitlines()) * 3) if "耗时明细" in title or "实际入模图片" in title else (10 if "完整原文" not in title else 8)
        lines = _wrap(text, body_font, width, maximum)
        height = 54 + len(lines) * (_line_height(body_font) + 6)
        laid_out.append((title, lines, height))
    leading = 2  # Scope summary and its detailed timing panel precede images.
    image_top = MARGIN + HEADER_HEIGHT + sum(section[2] + GAP for section in laid_out[:leading])
    goal_top = image_top
    goal_height = _goal_panel_height(frame) if batch is None else 0
    image_top += goal_height + (GAP if goal_height else 0)
    rows = (len(pictures) + IMAGE_COLUMNS - 1) // IMAGE_COLUMNS
    grid_height = rows * (IMAGE_PANEL_HEIGHT + GAP)
    bottom_h = sum(section[2] + GAP for section in laid_out[leading:])
    height = image_top + (grid_height or 62) + bottom_h + MARGIN
    canvas = Image.new("RGB", (CANVAS_WIDTH, height), BG)
    draw = ImageDraw.Draw(canvas)
    cycle = frame.cycle if frame.cycle is not None else frame.index
    title = f"任务第 {cycle} 轮 · 自主模式" if batch is None else f"任务第 {cycle} 轮 · 获取第 {batch}/{frame.batch_limit} 批"
    if pages > 1:
        title += f" · 第 {page}/{pages} 页"
    draw.text((MARGIN, MARGIN), title, font=_font(30), fill=TEXT)
    identity = f" · 日志 #{frame.index}" + (" · 任务 " + frame.task_id[:18] if frame.task_id else "")
    draw.text((MARGIN, MARGIN + 45), frame.when + identity + " · 图片为预览，完整原文按记录编号读取", font=small_font, fill=MUTED)

    def panel(y, section):
        heading, lines, panel_h = section
        draw.rounded_rectangle((MARGIN, y, CANVAS_WIDTH - MARGIN, y + panel_h), radius=8, fill=PANEL, outline=BORDER)
        draw.text((MARGIN + 12, y + 8), heading, font=small_font, fill=ACCENT)
        text_y = y + 38
        for line in lines:
            draw.text((MARGIN + 12, text_y), line, font=body_font, fill=TEXT)
            text_y += _line_height(body_font) + 6

    top_y = MARGIN + HEADER_HEIGHT
    for section in laid_out[:leading]:
        panel(top_y, section)
        top_y += section[2] + GAP
    if goal_height:
        _draw_goal_panel(canvas, frame, goal_top, goal_height)
    for index, picture in enumerate(pictures):
        row, column = divmod(index, IMAGE_COLUMNS)
        left = MARGIN + column * (panel_width() + GAP)
        top = image_top + row * (IMAGE_PANEL_HEIGHT + GAP)
        draw.rounded_rectangle((left, top, left + panel_width(), top + IMAGE_PANEL_HEIGHT), radius=8, fill=PANEL, outline=BORDER)
        label = picture.label + (f" · 本轮 {picture.count} 次，最后一次" if batch is None else "")
        draw.text((left + 10, top + 8), _ellipsize(label, body_font, panel_width() - 20), font=body_font, fill=ACCENT)
        draw.text((left + 10, top + 36), _ellipsize(picture.key, small_font, panel_width() - 20), font=small_font, fill=MUTED)
        box = autonomous_image_box(index, image_top)
        draw.rectangle(box, fill=PLACEHOLDER)
        if picture.image is None:
            _centered(draw, box, "已调用，未获得可显示图片", body_font, WARN)
        else:
            _paste(canvas, box, picture.image, draw, small_font)
        caption_lines = _wrap(autonomous_image_caption(picture), small_font, panel_width() - 20, 3)
        for offset, line in enumerate(caption_lines):
            draw.text((left + 10, top + IMAGE_PANEL_HEIGHT - 72 + offset * 22), line, font=small_font, fill=TEXT)
    if not pictures:
        empty = "本批未返回可显示图像，见下方工具结果。" if batch is not None else "本轮未调用图像；模型可以直接作出决策。"
        draw.text((MARGIN + 12, image_top + 12), empty, font=body_font, fill=MUTED)
    y = image_top + (grid_height or 62)
    for section in laid_out[leading:]:
        panel(y, section)
        y += section[2] + GAP
    return canvas


def _annotation_lines(annotation, title):
    if not isinstance(annotation, dict):
        return [title + "：无有效版本"]
    record_id = annotation.get("record_id") or annotation.get("annotation_record_id") or "未提供"
    return [title + f"：v{annotation.get('version', '?')} · 原文记录 {record_id}",
            "短标签：" + str(annotation.get("label") or "未提供"),
            "任务相关短总结：" + str(annotation.get("summary") or "未提供")]


def _image_request_sections(frame, request, images=None):
    images = request.get("images", []) if images is None else images
    all_images = request.get("images", [])
    retained = list(request.get("reuse_image_ids", []) or [])
    dropped = list(request.get("dropped_image_ids", []) or [])
    status = {"sent": "已提交，尚无完成回执", "completed": "已收到模型响应", "failed": "请求失败或结果未知"}.get(
        request.get("status"), str(request.get("status") or "未提供"))
    intro = [f"模型请求 #{request.get('model_request', '?')} · 状态：{status}",
             "用户任务：" + frame.goal,
             f"实际入模 {len(all_images)} 图，新增 {sum(image.get('origin') == 'new' for image in all_images)}、"
             f"复用 {sum(image.get('origin') == 'reused' for image in all_images)}。新增输入不表示新拍摄。",
             "请求开始：" + str(request.get("started_at") or "未记录")
             + "；提交时间(ns)：" + str(request.get("sent_at_unix_ns") or "未记录"),
             "输入清单记录：" + str(request.get("manifest_record_id") or "未提供"),
             "公开响应记录：" + str(request.get("response_record_id") or "未提供")]
    model_calls = [item for item in frame.calls if item.kind == "model" and item.model_request == request.get("model_request")]
    elapsed = _timing_window(model_calls)
    if elapsed is None and len(model_calls) == 1:
        elapsed = model_calls[0].seconds
    timing_rows = [row.replace("本轮", "本次请求") for row in _autonomous_timing_rows(
        SimpleNamespace(calls=model_calls, total_s=elapsed))]
    sections = [("本次实际输入与状态", "\n".join(intro)), ("本次模型请求耗时", "\n".join(timing_rows))]
    for image in images:
        image_id = str(image.get("image_id") or "未提供")
        origin = {"reused": "显式复用旧图", "new": "本次新增输入"}.get(image.get("origin"), "输入来源未标明")
        lines = ["图片编号：" + image_id + " · " + origin,
                 "本次总结状态：" + str(image.get("annotation_status") or "未提供")]
        metadata = image.get("metadata") if isinstance(image.get("metadata"), dict) else {}
        source = metadata.get("source_stream") or metadata.get("source_tool") or metadata.get("source") or metadata.get("topic")
        lines.append("原始来源：" + str(source or "未记录"))
        if metadata.get("role") == "task_reference":
            lines.append("任务参考图源文件：" + str(metadata.get("source_path") or metadata.get("name") or "未记录"))
            lines.append("导入时间(ns)：" + str(metadata.get("imported_at_unix_ns") or "未记录") + "；不是拍摄时间。")
        else:
            lines.append("原图拍摄时间(ns)：" + str(metadata.get("stamp_ns") or "未记录"))
            if metadata.get("stamp_ns") is None and metadata.get("created_at_ns") is not None:
                lines.append("原归档时间(ns)：" + str(metadata["created_at_ns"]) + "；不代替拍摄时间。")
        for key, title in (("requested_position", "原目标角"), ("reported_position", "原设备回读角")):
            if metadata.get(key):
                lines.append(title + "：" + _position_text(_pocket_position(metadata[key])))
        lines.extend(_annotation_lines(image.get("annotation_before"), "入模时有效版本"))
        lines.extend(_annotation_lines(image.get("annotation_after"), "本次公开总结"))
        if image.get("annotation_after") is None:
            lines.append("本次没有新的有效总结，不把旧版本冒充本次输出。")
        lines.append("下一请求：" + ("继续携带（模型已点名选择）" if image_id in retained else "不继续携带"))
        if image.get("display_error"):
            lines.append(str(image["display_error"]))
        sections.append(("逐图总结与下一次选择 · " + image_id, "\n".join(lines)))
    selection = ["下一请求保留旧图：" + ("、".join(retained) or "无"),
                 "下一请求移除旧图：" + ("、".join(dropped) or "无"),
                 "新图片仍由后续实际调用决定；这里的选择只描述旧图是否继续携带。"]
    if request.get("issues"):
        selection.append("协议检查：" + json.dumps(request["issues"], ensure_ascii=False, default=str))
    sections.append(("下一次图片选择", "\n".join(selection)))
    return sections


def render_image_request_frame(frame, request, *, images=None, page=1, pages=1):
    """Render actual delivered images, including reuse without any tool call."""
    if Image is None:
        raise RuntimeError("Pillow is unavailable")
    images = request.get("images", []) if images is None else images
    body_font, small_font = _font(22), _font(18)
    width = CANVAS_WIDTH - 2 * MARGIN - 24
    sections = _image_request_sections(frame, request, images)
    laid_out = []
    for title, text in sections:
        lines = _wrap(text, body_font, width, max(1, len(text) + text.count("\n") + 1))
        laid_out.append((title, lines, _panel_height(len(lines), small_font, body_font)))
    top = MARGIN + HEADER_HEIGHT
    image_top = top + sum(section[2] for section in laid_out[:2])
    rows = math.ceil(len(images) / IMAGE_COLUMNS)
    grid_h = rows * (IMAGE_PANEL_HEIGHT + GAP) if rows else 62
    height = image_top + grid_h + GAP + sum(section[2] for section in laid_out[2:]) + MARGIN
    canvas = Image.new("RGB", (CANVAS_WIDTH, height), BG)
    draw = ImageDraw.Draw(canvas)
    title = f"任务第 {frame.cycle or frame.index} 轮 · 模型请求 #{request.get('model_request', '?')} · 实际入模图片"
    if pages > 1:
        title += f" · 第 {page}/{pages} 页"
    draw.text((MARGIN, MARGIN), title, font=_font(30), fill=TEXT)
    draw.text((MARGIN, MARGIN + 45), frame.when + " · 标注版本固定为该次请求，不用后来标签覆盖旧页", font=small_font, fill=MUTED)
    y = top
    for heading, lines, panel_h in laid_out[:2]:
        y = _draw_panel(draw, y, heading, lines, panel_h, small_font, body_font)
    for index, image in enumerate(images):
        row, column = divmod(index, IMAGE_COLUMNS)
        left = MARGIN + column * (panel_width() + GAP)
        picture_top = image_top + row * (IMAGE_PANEL_HEIGHT + GAP)
        metadata = image.get("metadata") if isinstance(image.get("metadata"), dict) else {}
        label = image_request_title(image)
        draw.rounded_rectangle((left, picture_top, left + panel_width(), picture_top + IMAGE_PANEL_HEIGHT),
                               radius=8, fill=PANEL, outline=BORDER)
        draw.text((left + 10, picture_top + 8), _ellipsize(label, body_font, panel_width()-20), font=body_font, fill=ACCENT)
        draw.text((left + 10, picture_top + 36), str(image.get("image_id") or "图片编号未提供"), font=small_font, fill=MUTED)
        box = autonomous_image_box(index, image_top)
        draw.rectangle(box, fill=PLACEHOLDER)
        if image.get("image") is None:
            _centered(draw, box, "入模图片资产无法显示，见原始记录", body_font, WARN)
        else:
            _paste(canvas, box, image["image"], draw, small_font)
        picture = AutonomousImage("", "", label, metadata=metadata,
            history=metadata.get("historical") is True and metadata.get("role") != "task_reference",
            record_id=str(metadata.get("record_id") or ""))
        caption = autonomous_image_caption(picture)
        for offset, line in enumerate(_wrap(caption, small_font, panel_width() - 20, 3)):
            draw.text((left + 10, picture_top + IMAGE_PANEL_HEIGHT - 72 + offset * 22), line, font=small_font, fill=TEXT)
    if not images:
        draw.text((MARGIN + 12, image_top + 12), "本次没有提交图片；模型依据文字上下文决策。", font=body_font, fill=MUTED)
    y = image_top + grid_h + GAP
    for heading, lines, panel_h in laid_out[2:]:
        y = _draw_panel(draw, y, heading, lines, panel_h, small_font, body_font)
    return canvas


def _image_request_event(request):
    """Only public identities/annotations: never serialize image bytes or URLs."""
    result = {key: copy.deepcopy(request[key]) for key in (
        "model_request", "manifest_record_id", "response_record_id", "status", "started_at",
        "sent_at_unix_ns", "annotation_record_ids", "reuse_image_ids", "dropped_image_ids", "issues") if key in request}
    result["images"] = []
    for image in request.get("images", []):
        info = {key: copy.deepcopy(image[key]) for key in (
            "image_id", "origin", "annotation_status", "annotation_before", "annotation_after", "display_error") if key in image}
        metadata = image.get("metadata") if isinstance(image.get("metadata"), dict) else {}
        info["metadata"] = {key: copy.deepcopy(metadata[key]) for key in (
            "role", "reference_id", "name", "source_path", "source_request_id", "source", "source_tool",
            "source_stream", "topic", "stamp_ns", "created_at_ns", "imported_at_unix_ns", "width", "height",
            "requested_position", "reported_position", "angle_reference", "historical", "fresh",
            "sensor", "view", "resolution", "jpeg_width", "jpeg_height", "map_session_id", "snapshot_id") if key in metadata}
        result["images"].append(info)
    return result


def _reference_value(reference, key, default=""):
    return reference.get(key, default) if isinstance(reference, dict) else getattr(reference, key, default)


def build_reference_initialization_frame(context) -> ReferenceInitializationFrame:
    """Load immutable assets before queueing; the task DB may close afterward."""
    store = getattr(context, "store", None)
    entries = []
    for reference in getattr(context, "references", []) or []:
        entry = ReferenceInitializationEntry(**{
            key: str(_reference_value(reference, key) or "") for key in (
                "reference_id", "name", "source_path", "image_id", "image_record_id",
                "description_record_id", "status", "error")})
        entry.annotation_status = str(_reference_value(reference, "annotation_status") or "")
        if entry.image_id and store is not None:
            try:
                entry.metadata, entry.image = store.get_image(entry.image_id)
            except (OSError, KeyError, ValueError, TypeError) as exc:
                entry.error = entry.error or "参考图片资产无法读取：" + type(exc).__name__
        if entry.description_record_id and store is not None:
            try:
                record = store.get_record(entry.description_record_id)
                content = record.get("content", "")
                entry.description = (str(content.get("description", "")) if isinstance(content, dict)
                                     else str(content))
            except (OSError, KeyError, ValueError, TypeError) as exc:
                entry.error = entry.error or "参考图说明无法读取：" + type(exc).__name__
        if entry.image_id and store is not None:
            try:
                latest = getattr(store, "latest_image_annotation", None)
                annotation = latest(entry.image_id) if callable(latest) else None
                entry.annotation = copy.deepcopy(annotation) if isinstance(annotation, dict) else {}
            except (OSError, KeyError, ValueError, TypeError):
                entry.annotation = {}
        entries.append(entry)
    return ReferenceInitializationFrame(
        request_id=str(getattr(context, "request_id", "") or ""),
        status=str(getattr(context, "status", "") or ""), entries=entries,
        record_ids=list(dict.fromkeys(str(item) for item in (getattr(context, "record_ids", []) or []))),
        calls=list(getattr(context, "trace_timings", []) or []), total_s=getattr(context, "trace_total_s", None),
        error=str(getattr(context, "error", "") or getattr(context, "trace_error", "") or ""),
        when=datetime.now().isoformat(timespec="seconds"))


def _reference_pages(frame):
    font = _font(22)
    width = CANVAS_WIDTH - 2 * MARGIN - 24
    pages = []
    for entry in frame.entries:
        text = entry.description or "尚无参考图说明。"
        # A display page wraps the original text; no description is truncated.
        lines = _wrap(text, font, width, max(1, len(text) + text.count("\n") + 1))
        pages.extend((entry, lines[start:start + 24]) for start in range(0, len(lines), 24))
    return pages or [(None, ["本次没有可显示的参考图片。"])]


def render_reference_initialization_frame(frame, entry, description_lines, *, page=1, pages=1):
    if Image is None:
        raise RuntimeError("Pillow is unavailable")
    body_font, small_font = _font(22), _font(18)
    width = CANVAS_WIDTH - 2 * MARGIN - 24
    rows = ["阶段：任务参考图预理解 · 状态：" + frame.status, "所属输入：" + frame.request_id]
    if entry is not None:
        rows.extend(["参考图：" + entry.name + " · " + entry.reference_id, "源文件：" + entry.source_path,
                     "图片编号：" + entry.image_id, "原图记录：" + entry.image_record_id,
                     "模型生成说明记录：" + entry.description_record_id + " · 状态：" + entry.status])
        if entry.error:
            rows.append("参考图错误：" + entry.error)
    if frame.error:
        rows.append("初始化错误：" + frame.error)
    rows.append("原图为用户提供的任务参考，不表示机器人当前位置；导入时间不是拍摄时间。")
    timing = [line.replace("本轮", "预理解") for line in _autonomous_timing_rows(
        SimpleNamespace(calls=frame.calls, total_s=frame.total_s))]
    sections = [("参考图与原文编号", "\n".join(rows)), ("预理解耗时明细", "\n".join(timing))]
    if entry is not None:
        sections.append(("初始化短标签与任务相关短总结", "\n".join(
            ["短总结状态：" + (entry.annotation_status or "未记录")]
            + _annotation_lines(entry.annotation or None, "初始化有效版本"))))
    sections.append(("模型生成的参考图说明（完整原文分页面展示）", "\n".join(description_lines)))
    if frame.record_ids:
        sections.append(("初始化原始记录", "；".join(frame.record_ids)))
    laid_out = []
    for title, text in sections:
        lines = _wrap(text, body_font, width, max(1, len(text) + text.count("\n") + 1))
        height = _panel_height(len(lines), small_font, body_font)
        laid_out.append((title, lines, height))
    top = MARGIN + HEADER_HEIGHT
    image_top = top + sum(section[2] for section in laid_out[:2])
    image_h = IMAGE_PANEL_HEIGHT if entry is not None else 62
    height = image_top + image_h + GAP + sum(section[2] for section in laid_out[2:]) + MARGIN
    canvas = Image.new("RGB", (CANVAS_WIDTH, height), BG)
    draw = ImageDraw.Draw(canvas)
    title = f"任务参考图预理解 #{frame.index:04d}"
    if pages > 1:
        title += f" · 第 {page}/{pages} 页"
    draw.text((MARGIN, MARGIN), title, font=_font(30), fill=TEXT)
    draw.text((MARGIN, MARGIN + 45), frame.when + " · 独立初始化日志，不计入导航轮次或获取预算", font=small_font, fill=MUTED)
    y = top
    for heading, lines, panel_h in laid_out[:2]:
        y = _draw_panel(draw, y, heading, lines, panel_h, small_font, body_font)
    if entry is not None:
        box = (MARGIN + 8, image_top + 8, CANVAS_WIDTH - MARGIN - 8, image_top + image_h - 8)
        draw.rounded_rectangle((MARGIN, image_top, CANVAS_WIDTH - MARGIN, image_top + image_h),
                               radius=8, fill=PANEL, outline=BORDER)
        if entry.image is None:
            _centered(draw, box, "参考图片未成功导入或资产不可用", body_font, WARN)
        else:
            _paste(canvas, box, entry.image, draw, small_font)
    y = image_top + image_h + GAP
    for heading, lines, panel_h in laid_out[2:]:
        y = _draw_panel(draw, y, heading, lines, panel_h, small_font, body_font)
    return canvas


class TraceRecorder:
    def __init__(self, directory: Path):
        self.directory = directory
        self.enabled = Image is not None
        self._queue: queue.Queue = queue.Queue(maxsize=QUEUE_SIZE)
        self._thread: threading.Thread | None = None
        self._closed = False
        self._counts: dict[str, int] = {}
        self._lock = threading.Lock()
        self.last_frame: Frame | None = None

    @classmethod
    def open(cls) -> "TraceRecorder":
        root = Path(os.environ.get("VLN_TRACE_DIR", str(ROOT / "traces")))
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        directory = root / f"{stamp}_{os.getpid()}"
        directory.mkdir(parents=True, exist_ok=True)
        os.environ["VLN_TRACE_RUN_DIR"] = str(directory)
        recorder = cls(directory)
        recorder.start()
        return recorder

    def start(self) -> None:
        if not self.enabled or self._thread is not None:
            if Image is None:
                print("trace recorder disabled: install pillow in the agent environment", file=sys.stderr, flush=True)
            return
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self.enabled = False
            print(f"trace recorder disabled: {exc}", file=sys.stderr, flush=True)
            return
        self._thread = threading.Thread(target=self._loop, name="vln-trace-recorder", daemon=True)
        self._thread.start()
        self.event("recorder_start")
        print(f"trace frames -> {self.directory}", file=sys.stderr, flush=True)

    def event(self, event: str, **details) -> None:
        if self._thread is None:
            return
        row = {"time": datetime.now().isoformat(timespec="milliseconds"), "event": event, **details}
        try:
            with self._lock:
                with (self.directory / "events.jsonl").open("a", encoding="utf-8") as handle:
                    handle.write(json.dumps(row, ensure_ascii=False) + "\n")
        except OSError as exc:
            print(f"trace event write failed: {exc}", file=sys.stderr, flush=True)

    def record_run(self, agent, user_input, result, error=None, calls: list[ToolTiming] | None = None, total_s: float | None = None) -> None:
        if not self.enabled or self._closed or self._thread is None:
            return
        try:
            frame = build_frame(agent, user_input, result, error, calls=calls, total_s=total_s)
            self.last_frame = frame
            with self._lock:
                self._counts[frame.kind] = self._counts.get(frame.kind, 0) + 1
                frame.index = self._counts[frame.kind]
            self.event("frame_queued", kind=frame.kind, index=frame.index)
            self.event("pocket3_round", kind=frame.kind, index=frame.index, **frame.pocket3)
            if frame.phone_prefetch:
                self.event("phone_prefetch", kind=frame.kind, index=frame.index, metadata=frame.phone_prefetch)
            self._enqueue(frame)
        except Exception as exc:
            self.event("frame_error", error_type=type(exc).__name__)
            traceback.print_exc(file=sys.stderr)

    def record_autonomous_run(self, context, result=None, error=None, calls=None, total_s=None) -> None:
        # MemoryStore has already archived the original events. Drawing is a
        # separate optional consumer, including when Pillow cannot be loaded.
        if not self.enabled or self._closed or self._thread is None or getattr(context, "trace_written", False):
            return
        try:
            frame = build_autonomous_frame(context, result, error, calls, total_s)
            # Interactive tasks share a recorder but each task restarts cycle=1.
            # Allocate filenames globally while retaining the task-local cycle.
            with self._lock:
                frame.index = max(self._counts.get("nav", 0) + 1, frame.index)
                self._counts["nav"] = frame.index
            self.last_frame = frame
            self._enqueue(frame)
            context.trace_written = True
            self.event("autonomous_frame_queued", kind=frame.kind, index=frame.index,
                       batches_used=frame.batches_used, model_count=frame.model_count,
                       raw_record_ids=frame.raw_record_ids, batch_limit=frame.batch_limit,
                       timings=[vars(item) for item in frame.calls],
                       image_requests=[_image_request_event(request) for request in frame.image_requests])
        except Exception as exc:
            self.event("frame_error", error_type=type(exc).__name__)
            traceback.print_exc(file=sys.stderr)

    def record_reference_initialization(self, context) -> None:
        """Finalize only after the caller has stored descriptions and statuses."""
        if (not self.enabled or self._closed or self._thread is None
                or getattr(context, "trace_reference_written", False)):
            return
        try:
            frame = build_reference_initialization_frame(context)
            with self._lock:
                frame.index = self._counts.get("reference_init", 0) + 1
                self._counts["reference_init"] = frame.index
            self.last_frame = frame
            self._enqueue(frame)
            context.trace_reference_written = True
            self.event("reference_initialization", phase="reference_initialization", index=frame.index,
                       request_id=frame.request_id, status=frame.status, reference_ids=[entry.reference_id for entry in frame.entries],
                       record_ids=frame.record_ids, timings=[vars(item) for item in frame.calls], total_s=frame.total_s)
        except Exception as exc:
            self.event("reference_initialization_error", phase="reference_initialization", error_type=type(exc).__name__)

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self.enabled = False
        thread = self._thread
        if thread is None:
            return
        self.event("flush_start", pending=self._queue.unfinished_tasks)
        last_report = 0.0
        try:
            while thread.is_alive():
                try:
                    self._queue.put(None, timeout=0.25)
                    break
                except queue.Full:
                    if time.monotonic() - last_report >= 1:
                        print(f"trace 正在保存剩余 {self._queue.unfinished_tasks} 张；再次 Ctrl+C 可强制退出", file=sys.stderr, flush=True)
                        last_report = time.monotonic()
            while thread.is_alive():
                thread.join(timeout=0.25)
                if thread.is_alive() and time.monotonic() - last_report >= 1:
                    pending = max(0, self._queue.unfinished_tasks - 1)
                    print(f"trace 正在保存剩余 {pending} 张；再次 Ctrl+C 可强制退出", file=sys.stderr, flush=True)
                    last_report = time.monotonic()
        except KeyboardInterrupt:
            self.event("flush_interrupted", pending=self._queue.unfinished_tasks)
            raise
        self.event("flush_end", pending=self._queue.unfinished_tasks)

    def _enqueue(self, frame: Frame) -> None:
        while True:
            try:
                self._queue.put_nowait(frame)
                return
            except queue.Full:
                try:
                    dropped = self._queue.get_nowait()
                except queue.Empty:
                    continue
                self._queue.task_done()
                if dropped is not None:
                    self.event("frame_dropped", kind=dropped.kind, index=dropped.index, reason="queue_full")
                    print("trace recorder dropped an unfinished frame", file=sys.stderr, flush=True)

    def _loop(self) -> None:
        while True:
            item = self._queue.get()
            try:
                if item is None:
                    return
                self._write(item)
            except Exception as exc:
                self.event("frame_error", kind=item.kind, index=item.index, error_type=type(exc).__name__)
                traceback.print_exc(file=sys.stderr)
            finally:
                self._queue.task_done()

    def _write(self, frame: Frame) -> None:
        if isinstance(frame, ReferenceInitializationFrame):
            self._write_reference_initialization(frame)
            return
        if isinstance(frame, AutonomousFrame):
            self._write_autonomous(frame)
            return
        path = self.directory / f"{frame.kind}_{frame.index:04d}.png"
        tmp = path.with_name(path.name + ".part")
        try:
            render_frame(frame).save(tmp, format="PNG", compress_level=1)
            os.replace(tmp, path)
        finally:
            if tmp.exists():
                tmp.unlink()
        self.event("frame_written", kind=frame.kind, index=frame.index, file=path.name)
        print(f"trace {path.name}", file=sys.stderr, flush=True)

    def _write_reference_initialization(self, frame):
        pages = _reference_pages(frame)
        for index, (entry, lines) in enumerate(pages, 1):
            suffix = "" if index == 1 else f"_p{index}"
            path = self.directory / f"reference_init_{frame.index:04d}{suffix}.png"
            temporary = path.with_name(path.name + ".part")
            try:
                render_reference_initialization_frame(frame, entry, lines, page=index, pages=len(pages)).save(
                    temporary, format="PNG", compress_level=1)
                os.replace(temporary, path)
            finally:
                if temporary.exists():
                    temporary.unlink()
            self.event("frame_written", phase="reference_initialization", kind=frame.kind,
                       index=frame.index, file=path.name, record_ids=frame.record_ids)
            print(f"trace {path.name}", file=sys.stderr, flush=True)

    def _write_autonomous(self, frame: AutonomousFrame) -> None:
        def save(path, renderer=None, **kwargs):
            tmp = path.with_name(path.name + ".part")
            try:
                (renderer or render_autonomous_frame)(frame, **kwargs).save(tmp, format="PNG", compress_level=1)
                os.replace(tmp, path)
            finally:
                if tmp.exists():
                    tmp.unlink()
            self.event("frame_written", kind=frame.kind, index=frame.index, file=path.name,
                       autonomous=True, raw_record_ids=frame.raw_record_ids)
            print(f"trace {path.name}", file=sys.stderr, flush=True)

        base = f"nav_{frame.index:04d}"
        if frame.goal_visual and frame.goal_visual.get("prepared"):
            frame.goal_visual = render_prepared_goal_visual(frame.goal_visual, _font(20))
        save(self.directory / (base + ".png"))
        if frame.goal_visual:
            try:
                path = self.directory / (base + "_goal.json")
                temporary = path.with_name(path.name + ".part")
                try:
                    temporary.write_text(json.dumps({
                        "cycle": frame.cycle or frame.index,
                        "derived_log_only": True,
                        "details": frame.goal_visual.get("details", {}),
                        "error": frame.goal_visual.get("error"),
                    }, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
                    os.replace(temporary, path)
                finally:
                    if temporary.exists():
                        temporary.unlink()
                if frame.goal_visual.get("image"):
                    save(self.directory / (base + "_goal.png"), renderer=render_goal_summary_frame)
            except Exception as exc:
                self.event("goal_frame_error", kind=frame.kind, index=frame.index,
                           error_type=type(exc).__name__)
        batches = sorted({call.batch for call in frame.batch_calls if call.batch > 0 and call.name != "step"})
        for batch in batches:
            pictures = [picture for call in frame.batch_calls if call.batch == batch for picture in call.images]
            pages = max(1, math.ceil(len(pictures) / AUTONOMOUS_IMAGES_PER_PAGE))
            for page in range(pages):
                suffix = "" if page == 0 else f"_p{page + 1}"
                path = self.directory / f"{base}_batch_{batch:02d}{suffix}.png"
                selected = pictures[page * AUTONOMOUS_IMAGES_PER_PAGE:(page + 1) * AUTONOMOUS_IMAGES_PER_PAGE]
                save(path, pictures=selected, batch=batch, page=page + 1, pages=pages)
        for number, request in enumerate(frame.image_requests, 1):
            images = request.get("images", [])
            pages = max(1, math.ceil(len(images) / AUTONOMOUS_IMAGES_PER_PAGE))
            for page in range(pages):
                suffix = "" if page == 0 else f"_p{page + 1}"
                path = self.directory / f"{base}_request_{number:02d}{suffix}.png"
                selected = images[page * AUTONOMOUS_IMAGES_PER_PAGE:(page + 1) * AUTONOMOUS_IMAGES_PER_PAGE]
                try:
                    save(path, renderer=render_image_request_frame, request=request, images=selected,
                         page=page + 1, pages=pages)
                except Exception as exc:
                    self.event("request_frame_error", kind=frame.kind, index=frame.index,
                               model_request=request.get("model_request"), error_type=type(exc).__name__)


def _make_timing_hooks(inner, notify=None):
    from agents.lifecycle import RunHooksBase

    class TimingHooks(RunHooksBase):
        def __init__(self, wrapped):
            self._inner = wrapped
            self._order: list[str] = []
            self._started: dict[str, tuple[str, float]] = {}
            self._ended: dict[str, float] = {}
            self._spans: list[tuple] = []
            self._llm_n = 0
            self._llm_stack: list[tuple[int, float]] = []
            self._items: list = []
            self._arguments: dict[str, object] = {}
            self._origin = time.perf_counter()
            self._model_metadata = {}
            self._tool_metadata = {}

        def _timing(self, start, name, kind, end, phases, metadata):
            seconds = max(0.0, end - start)
            phases = dict(phases or {})
            network, server = phases.get("network_s"), phases.get("server_s")
            measured = (network + server if isinstance(network, (int, float)) and isinstance(server, (int, float))
                        else sum(phases.get(key) or 0 for key in ("connect_s", "upload_s", "response_wait_s", "download_s")))
            return ToolTiming(name, seconds, kind, network, server, bool(phases.get("estimate")),
                              started_s=max(0, start - self._origin), ended_s=max(0, end - self._origin),
                              phases=phases, unattributed_s=max(0, seconds - measured) if kind == "model" else None,
                              **metadata)

        def _archive(self, context, timing):
            state = getattr(context, "context", None)
            store = getattr(state, "store", None)
            if store is not None:
                try:
                    store.add_record("execution_timing", vars(timing), cycle=state.cycle,
                                     source=timing.name, batch=timing.batch, call_id=timing.call_id or None)
                except Exception as exc:
                    self._notify("timing_archive_error", error_type=type(exc).__name__)

        def _notify(self, event, **details):
            if notify is not None:
                notify(event, **details)

        async def _forward(self, name: str, *args):
            method = getattr(self._inner, name, None) if self._inner is not None else None
            if method is not None:
                await method(*args)

        def _tool_name(self, context, tool) -> str:
            raw = getattr(context, "tool_name", None) or getattr(tool, "name", None) or "tool"
            return _leaf(str(raw))

        async def on_llm_start(self, context, agent, system_prompt, input_items):
            # Execution-state checks can pause before a model is contacted.
            # Do not count that bookkeeping/pause as a model network request.
            await self._forward("on_llm_start", context, agent, system_prompt, input_items)
            self._llm_n += 1
            self._llm_stack.append((self._llm_n, time.perf_counter()))
            self._model_metadata[self._llm_n] = {"started_at": datetime.now().isoformat(timespec="milliseconds"),
                                                  "model_request": self._llm_n}
            self._notify("model_start", name=f"模型 #{self._llm_n}", **self._model_metadata[self._llm_n])

        async def on_llm_end(self, context, agent, response):
            end = time.perf_counter()
            if self._llm_stack:
                number, start = self._llm_stack.pop()
                phases = _http_split_for_window(start, end)
                metadata = {**self._model_metadata[number], "ended_at": datetime.now().isoformat(timespec="milliseconds")}
                self._spans.append((start, f"模型 #{number}", "model", end, phases, metadata))
                timing = self._timing(start, f"模型 #{number}", "model", end, phases, metadata)
                self._notify("model_end", **vars(timing))
                self._archive(context, timing)
            await self._forward("on_llm_end", context, agent, response)

        async def on_agent_start(self, context, agent):
            await self._forward("on_agent_start", context, agent)

        async def on_agent_end(self, context, agent, output):
            await self._forward("on_agent_end", context, agent, output)

        async def on_handoff(self, context, from_agent, to_agent):
            await self._forward("on_handoff", context, from_agent, to_agent)

        async def on_tool_start(self, context, agent, tool):
            cid = str(getattr(context, "tool_call_id", None) or f"tool-{len(self._order)}")
            self._order.append(cid)
            self._started[cid] = (self._tool_name(context, tool), time.perf_counter())
            name = self._started[cid][0]
            arguments = getattr(context, "tool_arguments", "")
            state = getattr(context, "context", None)
            raw = next((item for item in getattr(state, "batch_calls", []) if item.get("call_id") == cid), {})
            self._tool_metadata[cid] = {"started_at": datetime.now().isoformat(timespec="milliseconds"),
                                        "call_id": cid, "model_request": self._llm_n or None,
                                        "batch": raw.get("batch")}
            self._arguments[cid] = arguments
            self._items.append(SimpleNamespace(type="tool_call_item", call_id=cid, tool_name=name,
                                               raw_item={"arguments": arguments}))
            details = _pocket_details(name, arguments) if name in _POCKET_TOOLS else {}
            self._notify("tool_start", **{"name": name, **self._tool_metadata[cid], **details})
            await self._forward("on_tool_start", context, agent, tool)

        async def on_tool_end(self, context, agent, tool, result):
            cid = str(getattr(context, "tool_call_id", None) or "")
            end = time.perf_counter()
            if cid in self._started and cid not in self._ended:
                self._finish_tool(cid, end, result, context)
            else:
                name = self._tool_name(context, tool)
                for existing in self._order:
                    if existing in self._ended:
                        continue
                    if self._started[existing][0] == name:
                        self._finish_tool(existing, end, result, context)
                        break
            await self._forward("on_tool_end", context, agent, tool, result)

        def _finish_tool(self, cid: str, end: float, result, context=None) -> None:
            name, start = self._started[cid]
            self._ended[cid] = end
            metadata = {**self._tool_metadata[cid], "ended_at": datetime.now().isoformat(timespec="milliseconds")}
            self._spans.append((start, name, "mcp", end, None, metadata))
            self._items.append(SimpleNamespace(type="tool_call_output_item", call_id=cid, output=result))
            details = {}
            if name in _POCKET_TOOLS:
                text = _clean_text("\n".join(_part_text(part) for part in _parts(result) if _part_text(part)))
                details = _pocket_details(name, self._arguments.get(cid), text)
                details["call_id"] = cid
            timing = self._timing(start, name, "mcp", end, None, metadata)
            self._notify("tool_end", **{**vars(timing), **details})
            self._archive(context, timing)

        def pending(self) -> list[str]:
            return ([f"模型 #{number}" for number, _ in self._llm_stack]
                    + [name for cid, (name, _) in self._started.items() if cid not in self._ended])

        def partial_result(self):
            return SimpleNamespace(new_items=list(self._items), final_output="")

        def timings(self) -> list[ToolTiming]:
            now = time.perf_counter()
            spans = list(self._spans)
            for number, start in self._llm_stack:
                spans.append((start, f"模型 #{number}", "model", now, _http_split_for_window(start, now),
                              self._model_metadata.get(number, {"model_request": number})))
            for cid, (name, start) in self._started.items():
                if cid not in self._ended:
                    spans.append((start, name, "mcp", now, None, self._tool_metadata.get(cid, {})))
            spans.sort(key=lambda item: item[0])
            rows = []
            for start, name, kind, end, phases, metadata in spans:
                rows.append(self._timing(start, name, kind, end, phases, metadata))
            return rows

    return TimingHooks(inner)


def _wrap_run(original, recorder: TraceRecorder):
    async def run(cls, starting_agent, input, **kwargs):
        started = time.perf_counter()
        agent_name = str(getattr(starting_agent, "name", ""))
        round_context = kwargs.get("context")
        reference_initialization = bool(getattr(round_context, "reference_initialization", False))
        if reference_initialization:
            round_context.trace_finalize = recorder.record_reference_initialization
        if (getattr(round_context, "autonomous", False) or reference_initialization) and not hasattr(round_context, "trace_origin_perf"):
            round_context.trace_origin_perf = started

        def record(result, error):
            timings, total = hooks.timings(), time.perf_counter() - started
            if reference_initialization:
                round_context.trace_timings = list(getattr(round_context, "trace_timings", [])) + timings
                round_context.trace_total_s = time.perf_counter() - round_context.trace_origin_perf
                round_context.trace_error = "" if error is None else type(error).__name__ + ": " + str(error)
                round_context.model_requests = max(getattr(round_context, "model_requests", 0), hooks._llm_n)
            elif getattr(round_context, "autonomous", False):
                if error is not None:
                    try:
                        from .image_context import mark_image_request_failed
                        mark_image_request_failed(round_context, type(error).__name__)
                    except Exception as exc:
                        recorder.event("image_request_archive_error", error_type=type(exc).__name__)
                # A provider may return plain text despite required tools. The
                # caller continues the same round, without spending a new budget.
                # Render once the round actually terminates, retaining timings
                # from all Runner invocations that belong to it.
                accumulated = list(getattr(round_context, "trace_timings", [])) + timings
                round_context.trace_timings = accumulated
                round_context.trace_total_s = time.perf_counter() - round_context.trace_origin_perf
                recorder.event("round_timing", cycle=round_context.cycle, total_s=round_context.trace_total_s,
                               timings=[vars(item) for item in accumulated])
                retry_pending = (getattr(round_context, "motion_backend", "direct") == "lidar"
                                 and error is not None and _transient_api_error(error))
                if getattr(round_context, "terminal_result", None) or (error is not None and not retry_pending):
                    store = getattr(round_context, "store", None)
                    if store is not None and not getattr(round_context, "trace_timing_archived", False):
                        try:
                            store.add_record("round_timing", {"total_s": round_context.trace_total_s,
                                             "timings": [vars(item) for item in accumulated]},
                                             cycle=round_context.cycle, source="trace")
                            round_context.trace_timing_archived = True
                        except Exception as exc:
                            recorder.event("timing_archive_error", error_type=type(exc).__name__)
                    recorder.record_autonomous_run(round_context, result, error, calls=accumulated,
                                                   total_s=round_context.trace_total_s)
            else:
                recorder.record_run(starting_agent, input, result, error, calls=timings, total_s=total)

        def emit(event, **details):
            origin = getattr(round_context, "trace_origin_perf", started)
            elapsed = round(time.perf_counter() - origin, 3)
            recorder.event(event, agent=agent_name, elapsed_s=elapsed,
                           cycle=getattr(round_context, "cycle", None),
                           **({"phase": "reference_initialization"} if reference_initialization else {}), **details)
            name = details.get("name", "")
            if event == "waiting":
                message = "仍在等待：" + "、".join(details["pending"] or ["模型与工具调度"])
            else:
                label = {"run_start": "本轮开始", "model_start": "请求开始", "model_end": "请求完成",
                         "tool_start": "工具开始", "tool_end": "工具完成", "run_end": "本轮完成",
                         "run_cancelled": "本轮已取消", "run_error": "本轮出错",
                         "timing_archive_error": "计时归档失败"}.get(event, event)
                message = f"{name} {label}".strip()
            print(f"[trace +{elapsed:.1f}s] {'预理解 ' if reference_initialization else ''}{message}", file=sys.stderr, flush=True)

        hooks = _make_timing_hooks(kwargs.get("hooks"), emit)
        hooks._origin = getattr(round_context, "trace_origin_perf", started)
        if getattr(round_context, "autonomous", False) or reference_initialization:
            hooks._llm_n = int(getattr(round_context, "model_requests", 0))
        kwargs["hooks"] = hooks

        async def report_waiting():
            while True:
                await asyncio.sleep(PROGRESS_INTERVAL_S)
                emit("waiting", pending=hooks.pending())

        emit("run_start")
        progress = asyncio.create_task(report_waiting())
        try:
            result = await original(cls, starting_agent, input, **kwargs)
        except BaseException as exc:
            cancelled = isinstance(exc, (asyncio.CancelledError, KeyboardInterrupt))
            emit("run_cancelled" if cancelled else "run_error", error_type=type(exc).__name__)
            partial = None if _items_of(None, exc) else hooks.partial_result()
            record(partial, exc)
            raise
        else:
            emit("run_end")
            record(result, None)
            return result
        finally:
            progress.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await progress

    return run


def install(recorder: TraceRecorder, runner_cls=None) -> None:
    if runner_cls is None:
        from agents import Runner as runner_cls
    install_http_probe()
    runner_cls.run = classmethod(_wrap_run(runner_cls.run.__func__, recorder))


def _transient_api_error(exc):
    # Reference initialization wraps SDK failures with its own public error.
    seen = set()
    while exc is not None and id(exc) not in seen:
        seen.add(id(exc))
        name = type(exc).__name__
        status = getattr(exc, "status_code", None)
        if (name in {"APIConnectionError", "APITimeoutError", "RateLimitError", "ConnectError", "ReadTimeout", "ConnectTimeout"}
                or status in {408, 409, 429} or isinstance(status, int) and status >= 500):
            return True
        exc = getattr(exc, "__cause__", None)
    return False
