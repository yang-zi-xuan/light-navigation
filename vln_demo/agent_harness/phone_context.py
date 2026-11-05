"""Fetch the ordinary phone image before a navigation model request."""
from __future__ import annotations

import asyncio
import base64
import io
import json
import math
import re
import time
from dataclasses import dataclass

from PIL import Image


PHONE_MARKER = "[本轮预取手机普通图]"
PHONE_END_MARKER = "[/本轮预取手机普通图]"
_MIMES = {"image/jpeg": "JPEG", "image/png": "PNG", "image/webp": "WEBP", "image/gif": "GIF"}
_FLAGS = {"ok", "fresh", "available", "timestamp_valid", "image_present", "upstream_ok"}
_NUMBERS = {"stamp_ns", "receive_time_ns", "age_ms", "source_age_ms", "freshness_limit_ms", "width", "height",
            "jpeg_width", "jpeg_height", "cycle", "requested_at_unix_ns", "received_at_unix_ns",
            "received_at_monotonic_ns", "prefetch_seconds", "decoded_width", "decoded_height"}
_TEXT = {"sensor", "topic", "frame_id", "encoding", "timestamp_source", "source", "acquisition", "error"}


class _PrefetchError(Exception):
    pass


def _field(value, key, default=None):
    return value.get(key, default) if isinstance(value, dict) else getattr(value, key, default)


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value)
    except (ValueError, TypeError, OverflowError):
        return False


def _safe_text(value):
    # Do not copy raw content blocks or exception messages into metadata.
    value = re.sub(r"data:image/[^\s\"']+", "[image omitted]", value)
    value = re.sub(r"[A-Za-z0-9+/]{80,}={0,2}", "[encoded data omitted]", value)
    return value[:300]


def _metadata(value):
    result = {}
    if not isinstance(value, dict):
        return result
    for key, item in value.items():
        if key in _FLAGS and isinstance(item, bool):
            result[key] = item
        elif key in _NUMBERS and (item is None or _finite(item)):
            result[key] = item
        elif key in _TEXT and isinstance(item, str):
            result[key] = _safe_text(item)
    return result


def _image(data, mime):
    if mime not in _MIMES or not isinstance(data, str) or not data:
        raise ValueError("Unsupported phone image encoding")
    payload = base64.b64decode("".join(data.split()), validate=True)
    if not payload:
        raise ValueError("Empty phone image")
    with Image.open(io.BytesIO(payload)) as image:
        if image.format != _MIMES[mime] or getattr(image, "n_frames", 1) != 1:
            raise ValueError("Phone image content does not match its MIME type")
        width, height = image.size
        image.verify()
    with Image.open(io.BytesIO(payload)) as image:
        image.load()
    return "data:" + mime + ";base64," + base64.b64encode(payload).decode("ascii"), width, height


def _data_url(value):
    if not isinstance(value, str):
        raise ValueError("Phone image URL must be a data URL")
    match = re.fullmatch(r"data:(image/[a-zA-Z0-9.+-]+);base64,([A-Za-z0-9+/=\s]+)", value)
    if match is None:
        raise ValueError("Invalid phone image data URL")
    return _image(match[2], match[1])[0]


@dataclass
class PhoneObservation:
    metadata: dict
    image_url: str | None = None

    def message(self, prompt: str) -> dict:
        content = [{"type": "input_text", "text": prompt},
                   {"type": "input_text", "text": PHONE_MARKER + "\n"
                    + json.dumps(self.metadata, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
                    + "\n" + PHONE_END_MARKER}]
        if self.metadata.get("ok") is True and self.image_url is not None:
            content.append({"type": "input_image", "image_url": self.image_url, "detail": "auto"})
        return {"role": "user", "content": content}


async def prefetch_phone_context(server, cycle, timeout_s=3.0) -> PhoneObservation:
    started = time.monotonic()
    trusted = {"cycle": cycle if isinstance(cycle, int) and not isinstance(cycle, bool) else None,
               "source": "observe_phone_image", "acquisition": "program_prefetch",
               "requested_at_unix_ns": time.time_ns(), "received_at_unix_ns": None,
               "received_at_monotonic_ns": None}
    metadata = {"ok": False, "fresh": False, "image_present": False, **trusted}
    observation = PhoneObservation(metadata)
    try:
        if trusted["cycle"] is None or trusted["cycle"] < 1 or not _finite(timeout_s) or timeout_s <= 0:
            raise _PrefetchError("Invalid prefetch cycle or timeout")
        result = await asyncio.wait_for(server.call_tool("observe_phone_image", {}), timeout=timeout_s)
        trusted.update(received_at_unix_ns=time.time_ns(), received_at_monotonic_ns=time.monotonic_ns())
        blocks = _field(result, "content", [])
        source = None
        images = []
        for block in blocks or []:
            if _field(block, "type") == "text":
                candidate = json.loads(_field(block, "text", ""))
                if isinstance(candidate, dict) and source is None:
                    source = candidate
            elif _field(block, "type") == "image":
                images.append(block)
        if source is None:
            raise _PrefetchError("Phone image tool returned no metadata")
        metadata.update(_metadata(source), **trusted)
        metadata["upstream_ok"] = source.get("ok") is True
        if _field(result, "isError", _field(result, "is_error", False)):
            raise _PrefetchError("Phone image tool reported an error")
        if (source.get("ok") is not True or source.get("fresh", True) is not True
                or source.get("timestamp_valid", True) is not True or source.get("error")):
            raise _PrefetchError("Phone image is unavailable or stale")
        age, limit, received, stamp = (source.get(key) for key in ("age_ms", "freshness_limit_ms", "receive_time_ns", "stamp_ns"))
        if (not _finite(age) or not _finite(limit) or limit <= 0 or not 0 <= age <= limit
                or not isinstance(received, int) or isinstance(received, bool) or received <= 0
                or not isinstance(stamp, int) or isinstance(stamp, bool) or stamp <= 0):
            raise _PrefetchError("Phone image timing metadata is invalid or stale")
        if len(images) != 1:
            raise _PrefetchError("Phone image tool did not return exactly one native image")
        image = images[0]
        url, width, height = _image(_field(image, "data"), _field(image, "mimeType", _field(image, "mime_type")))
        # Ordinary MCP freshness uses receive time. Do not introduce a new wall-
        # clock cutoff: stamp_ns is a ROS publisher stamp, not exposure time.
        receive_age_ms = (time.monotonic_ns() - received) / 1e6
        if not 0 <= receive_age_ms <= limit:
            raise _PrefetchError("Phone image expired during prefetch")
        metadata.update(ok=True, fresh=True, image_present=True, decoded_width=width, decoded_height=height)
        observation.image_url = url
    except asyncio.CancelledError:
        raise
    except Exception as exc:
        # Exception strings can contain source JSON or image payloads.
        reason = ("Phone image prefetch timed out" if isinstance(exc, asyncio.TimeoutError)
                  else str(exc) if isinstance(exc, _PrefetchError)
                  else "Phone image prefetch failed: " + type(exc).__name__)
        source_error = metadata.get("error")
        metadata.update(ok=False, fresh=False, image_present=False,
                        error=source_error or reason, **trusted)
        observation.image_url = None
    finally:
        metadata["prefetch_seconds"] = max(0.0, time.monotonic() - started)
    return observation


def prefetched_phone_from_input(user_input):
    """Read only this turn's explicit marker and its immediately following image.

    This is a historical-input parser for trace/history, so do not re-age a
    previously valid image against the current time after a slow model call.
    """
    messages = user_input if isinstance(user_input, list) else [user_input]
    message = next((item for item in reversed(messages)
                    if isinstance(item, dict) and item.get("role") == "user"), None)
    if message is None or not isinstance(message.get("content"), list):
        return None
    parts = message["content"]
    for index in range(len(parts) - 1, -1, -1):
        part = parts[index]
        if not isinstance(part, dict) or part.get("type") not in {"input_text", "text"}:
            continue
        text = part.get("text")
        if not isinstance(text, str):
            continue
        lines = text.splitlines()
        if not lines or lines[0] != PHONE_MARKER:
            continue
        if len(lines) != 3 or lines[2] != PHONE_END_MARKER:
            return None
        metadata = None
        try:
            original = json.loads(lines[1])
            if not isinstance(original, dict) or original.get("source") != "observe_phone_image" or original.get("acquisition") != "program_prefetch":
                return None
            metadata = _metadata(original)
            if (metadata.get("ok") is not True or metadata.get("fresh", True) is not True
                    or metadata.get("image_present") is False):
                metadata.update(ok=False, image_present=False)
                return metadata, None
            adjacent = parts[index + 1] if index + 1 < len(parts) else None
            if not isinstance(adjacent, dict) or adjacent.get("type") != "input_image":
                raise ValueError("Prefetched phone image block is missing")
            return metadata, _data_url(adjacent.get("image_url"))
        except Exception:
            if metadata is not None:
                metadata.update(ok=False, image_present=False, error="Prefetched phone image block is invalid or missing")
                return metadata, None
            return None
    return None
