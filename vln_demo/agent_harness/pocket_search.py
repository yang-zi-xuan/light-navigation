"""Small, image-free records of directed Pocket observations for navigation."""
from __future__ import annotations

import json
import math


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        return value if math.isfinite(value) else None
    except OverflowError:
        return None


def _stamp(value):
    return value if isinstance(value, int) and not isinstance(value, bool) and value > 0 else None


def _position(value):
    if not isinstance(value, dict):
        return {}
    return {axis: number for axis in ("pan_deg", "tilt_deg")
            if (number := _number(value.get(axis))) is not None}


def _metadata(value, depth=0):
    """Accept MCP text/content wrappers; never traverse image payloads."""
    if depth > 6 or value is None:
        return None
    if isinstance(value, str):
        if not value.lstrip().startswith("{"):
            return None
        try:
            return _metadata(json.loads(value), depth + 1)
        except (ValueError, TypeError):
            return None
    if isinstance(value, dict):
        if value.get("sensor") == "pocket3_observation":
            return value
        if value.get("type") in ("image", "image_url", "input_image"):
            return None
        for key in ("text", "content", "output"):
            result = _metadata(value.get(key), depth + 1)
            if result is not None:
                return result
    elif isinstance(value, (list, tuple)):
        for part in value:
            result = _metadata(part, depth + 1)
            if result is not None:
                return result
    else:
        for key in ("text", "content", "output"):
            result = _metadata(getattr(value, key, None), depth + 1)
            if result is not None:
                return result
    return None


def pocket_observations(calls: list[tuple[str, object]]) -> list[dict]:
    """Project tool results, not model prose, into bounded search evidence.

    The Agent can expose an output and its raw wrapper for the same call. Keep
    only one copy. A successful view requires every requested post-aim frame.
    """
    records, seen = [], set()
    for name, output in calls:
        if name.replace(":", ".").replace("/", ".").split(".")[-1] != "observe_pocket3_at":
            continue
        data = _metadata(output)
        if data is None:
            continue
        requested = _position(data.get("requested_position"))
        reported = _position(data.get("reported_position"))
        resolution = data.get("resolution")
        if not isinstance(resolution, str):
            resolution = None
        selected = {"low": ("low",), "hd": ("hd",), "both": ("low", "hd")}.get(resolution, ())
        images = data.get("images") if isinstance(data.get("images"), dict) else {}
        confirmed = _stamp(data.get("state_confirmed_at_unix_ns"))
        stamps = {}
        for stream in selected:
            frame = images.get(stream)
            if not isinstance(frame, dict):
                continue
            stamp = _stamp(frame.get("stamp_ns"))
            if (frame.get("ok") is True and frame.get("fresh") is True
                    and frame.get("post_aim_frame") is True and stamp is not None
                    and confirmed is not None and stamp > confirmed):
                stamps[stream] = stamp
        usable = (data.get("ok") is True and len(requested) == len(reported) == 2
                  and bool(selected) and len(stamps) == len(selected))
        record = {
            "requested_position": requested, "reported_position": reported,
            "resolution": resolution if selected else None, "ok": usable,
            "stamp_ns": max(stamps.values()) if usable else None,
            "image_stamps_ns": stamps,
        }
        if not usable:
            record["error"] = str(data.get("error") or "云台取图未返回完整、有效的转向后新图")[:160]
        fingerprint = json.dumps(record, sort_keys=True, ensure_ascii=False, allow_nan=False)
        if fingerprint not in seen:
            seen.add(fingerprint)
            records.append(record)
        if len(records) >= 10:
            break
    return records


def pocket_observation_text(records: list[dict]) -> str:
    if not records:
        return ""
    return "本轮云台观察记录（设备参考系，非机身航向）：" + json.dumps(
        records, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
