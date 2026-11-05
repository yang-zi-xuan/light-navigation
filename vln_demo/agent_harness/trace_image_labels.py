"""Describe image provenance in trace titles without altering image assets."""
from __future__ import annotations

import io
import math


# Quality describes the named channel, never a guess made from pixel count.
_SOURCES = {
    "observe_phone_image": ("phone", "low"),
    "observe_phone_image_hd": ("phone", "hd"),
    "phone_image": ("phone", "low"),
    "phone_image_hd": ("phone", "hd"),
    "phone": ("phone", None),
    "observe_phone_history": ("phone", None),
    "observe_pocket3_image": ("pocket3", "low"),
    "observe_pocket3_image_hd": ("pocket3", "hd"),
    "pocket3_image": ("pocket3", "low"),
    "pocket3_image_hd": ("pocket3", "hd"),
    "pocket3": ("pocket3", None),
    "pocket3_observation": ("pocket3", None),
    "observe_pocket3_at": ("pocket3", None),
    "observe_realsense_color": ("realsense_rgb", None),
    "realsense_color": ("realsense_rgb", None),
    "observe_d435": ("depth", None),
    "d435": ("depth", None),
    "realsense_depth": ("depth", None),
    "depth_image": ("depth", None),
    "observe_lidar": ("lidar", None),
    "lidar_map": ("lidar", None),
}


def _source(value):
    if not isinstance(value, str):
        return None, None
    leaf = value.replace(":", ".").replace("/", ".").split(".")[-1].lower()
    return _SOURCES.get(leaf, (None, None))


def _topic_source(value):
    if not isinstance(value, str):
        return None, None
    topic = value.lower()
    if "/phone/" in topic:
        return "phone", "hd" if "image_hd" in topic else "low" if "image_raw" in topic else None
    if "/pocket3/" in topic:
        return "pocket3", "hd" if "image_hd" in topic else "low" if "image_low" in topic else None
    if "/realsense/" in topic and "/color/" in topic:
        return "realsense_rgb", None
    if "/depth/" in topic or "/realsense/" in topic and "depth" in topic:
        return "depth", None
    if "/navigation/map/" in topic:
        return "lidar", None
    return None, None


def _identity(metadata, source_hint):
    family = quality = None
    # Memory retrieval must retain the capture source, not become a generic
    # memory_read_image or camera image. Generic tools may need a sensor hint.
    for key in ("source_stream", "original_source_stream", "original_source_tool",
                "source_tool", "sensor", "original_source", "source"):
        candidate, channel = _source(metadata.get(key))
        if family is None and candidate:
            family = candidate
        if candidate == family and quality is None and channel:
            quality = channel
    for candidate, channel in (_source(source_hint), _topic_source(metadata.get("topic"))):
        if family is None and candidate:
            family = candidate
        if candidate == family and quality is None and channel:
            quality = channel
    resolution = metadata.get("resolution")
    if (family in {"phone", "pocket3"} and quality is None and
            isinstance(resolution, str) and resolution in {"low", "hd"}):
        quality = resolution
    return family, quality


def _positive_integer(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    if isinstance(value, int):
        return value if 0 < value <= 2147483647 else None
    if not math.isfinite(value) or value <= 0 or value != int(value):
        return None
    return int(value)


def _dimensions(metadata, image, family):
    if isinstance(image, (bytes, bytearray, memoryview)) and image:
        try:
            from PIL import Image
            with Image.open(io.BytesIO(bytes(image))) as decoded:
                return decoded.size
        except Exception:
            # A failed thumbnail must not prevent raw trace records being saved.
            pass
    keys = [("jpeg_width", "jpeg_height"), ("width", "height")]
    if family == "depth":
        # Source depth dimensions can differ from the actual grid preview.
        keys = [("preview_width", "preview_height"), ("grid_width", "grid_height")]
    for width_key, height_key in keys:
        width, height = _positive_integer(metadata.get(width_key)), _positive_integer(metadata.get(height_key))
        if width and height:
            return width, height
    return None


def image_source_title(metadata=None, image=None, source_hint=""):
    """Return source/channel and dimensions; no history or delivery prefix.

    ``image`` is the original encoded asset, not a log thumbnail. Decoded size
    takes precedence over source-camera dimensions and never chooses quality.
    """
    metadata = metadata if isinstance(metadata, dict) else {}
    family, quality = _identity(metadata, source_hint)
    if metadata.get("role") == "task_reference":
        family = "reference"
        name = metadata.get("name")
        name = " ".join(name.split()) if isinstance(name, str) else ""
        title = "任务参考图" + (" · " + name if name else "")
    elif family == "phone":
        title = {"low": "手机普通图（低清）", "hd": "手机高清图"}.get(quality, "手机图（清晰度未标明）")
    elif family == "pocket3":
        title = {"low": "Pocket 3 低清图", "hd": "Pocket 3 高清图"}.get(quality, "Pocket 3 图像（清晰度未标明）")
    elif family == "realsense_rgb":
        title = "RealSense RGB 彩色图"
    elif family == "depth":
        title = "RealSense D435 深度预览"
    elif family == "lidar":
        raw_view = metadata.get("view")
        view = {"fused": "ESDF与障碍融合图", "grid": "发布栅格", "overview": "总览", "local": "局部"}.get(raw_view, "视图未标明") if isinstance(raw_view, str) else "视图未标明"
        title = "雷达二维图 · " + view
    else:
        title = "来源未知图像"
    dimensions = _dimensions(metadata, image, family)
    return title + (" {}×{}".format(*dimensions) if dimensions else " · 尺寸未标明")


def image_request_title(entry):
    """Title for one actual model-input image, including delivery provenance."""
    entry = entry if isinstance(entry, dict) else {}
    metadata = entry.get("metadata") if isinstance(entry.get("metadata"), dict) else {}
    reference = metadata.get("role") == "task_reference"
    obtained_via = metadata.get("obtained_via")
    historical = not reference and (metadata.get("historical") is True or
                                    isinstance(obtained_via, str) and obtained_via in {"memory_read_image", "observe_phone_history"})
    if entry.get("origin") == "reused":
        prefix = "复用旧图"
    elif historical:
        prefix = "历史读取"
    else:
        prefix = "新增输入" if entry.get("origin") == "new" else "输入来源未标明"
    return prefix + " · " + image_source_title(metadata, entry.get("image"), entry.get("source", ""))
