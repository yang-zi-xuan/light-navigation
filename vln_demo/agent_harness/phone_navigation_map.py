"""Read exported phone views, or explicitly adjust the display and capture it."""
from __future__ import annotations

import asyncio
import base64
import io
import json
import math
import os
from pathlib import Path
import re
import signal
import sys


MAX_OUTPUT_BYTES = 6 * 1024 * 1024
MAX_IMAGE_BYTES = 4 * 1024 * 1024
PROCESS_TIMEOUT_SECONDS = 8.0
FRESHNESS_MS = 5000.0
CONTROL_TIMEOUT_SECONDS = 24.0


class MapReadFailure(Exception):
    pass


def format_viewport(value):
    """Only numeric geographic display metadata can enter model context."""
    if value is None:
        return None
    if not isinstance(value, dict):
        raise MapReadFailure("invalid_viewport_metadata")
    def number(key, low, high, obj=value):
        item = obj.get(key)
        if type(item) not in (int, float) or not math.isfinite(item) or not low <= item <= high:
            raise MapReadFailure("invalid_viewport_metadata")
        return item
    rid = value.get("request_id")
    status, source = value.get("status"), value.get("source")
    if (not isinstance(rid, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,80}", rid)
            or status not in {"applying", "applied", "error"} or source not in {"route_map", "route_screen"}):
        raise MapReadFailure("invalid_viewport_metadata")
    result = {"request_id": rid, "source": source, "status": status,
              "zoom": number("zoom", .125, 8), "offset_east_m": number("offset_east_m", -50000, 50000),
              "offset_north_m": number("offset_north_m", -50000, 50000)}
    if status == "error":
        error = value.get("error")
        allowed = {"api_key_missing", "sdk_unavailable", "map_timeout", "timeout", "cancelled", "invalid_request",
                   "invalid_response", "api_rejected", "network_error", "config_changed", "destroyed", "busy",
                   "location_unavailable", "map_render_timeout", "response_too_large"}
        result["error"] = error if error in allowed else "view_adjustment_failed"
    if status == "applied":
        result.update(base_zoom_level=number("base_zoom_level", 16, 16), zoom_level=number("zoom_level", 2, 20),
                      actual_zoom=number("actual_zoom", 2 ** -14, 16))
        if abs(result["actual_zoom"] - 2 ** (result["zoom_level"] - 16)) > .01:
            raise MapReadFailure("invalid_viewport_metadata")
        if value.get("anchor_source") not in {"gps", "coarse_location"}:
            raise MapReadFailure("invalid_viewport_metadata")
        result["anchor_source"] = value["anchor_source"]
        for key in ("origin", "center"):
            point = value.get(key)
            if not isinstance(point, dict) or point.get("coordinate_system") != "gcj02":
                raise MapReadFailure("invalid_viewport_metadata")
            result[key] = {"longitude": number("longitude", -180, 180, point),
                           "latitude": number("latitude", -90, 90, point), "coordinate_system": "gcj02"}
        bounds = value.get("bounds")
        if not isinstance(bounds, dict):
            raise MapReadFailure("invalid_viewport_metadata")
        result["bounds"] = {key: number(key, -limit, limit, bounds)
                            for key, limit in (("west", 180), ("south", 90), ("east", 180), ("north", 90))}
        if result["bounds"]["south"] > result["bounds"]["north"]:
            raise MapReadFailure("invalid_viewport_metadata")
    return result


def _metadata(source="route_map"):
    return {"ok": False, "available": False, "fresh": False, "map_ready": False,
            "source": source, "sensor": "phone_navigation_screen" if source == "route_screen" else "phone_navigation_map", "age_ms": None,
            "freshness_limit_ms": FRESHNESS_MS, "coordinate_system": "gcj02",
            "reference_only": True, "pixel_goal_supported": False}


def format_navigation_map(raw, source="route_map"):
    """Separate verified PNG bytes from a small, credential-free model context."""
    result = _metadata(source)
    if not isinstance(raw, dict):
        raise MapReadFailure("invalid_map_response")
    for key in ("available", "map_ready", "navigable", "navigation_ok", "preview"):
        if type(raw.get(key)) is bool:
            result[key] = raw[key]
    for key in ("session_id", "target_request_id", "route_id", "snapshot_id", "capture_method", "state", "status", "navigation_status"):
        value = raw.get(key)
        if isinstance(value, str) and re.fullmatch(r"[A-Za-z0-9_-]{0,128}", value):
            result[key] = value
    version = raw.get("route_version")
    if isinstance(version, str) and re.fullmatch(r"[a-f0-9]{64}", version):
        result["route_version"] = version
    if type(raw.get("seq")) is int and raw["seq"] >= 0:
        result["seq"] = raw["seq"]
    age = raw.get("age_ms")
    if type(age) in (float, int) and math.isfinite(age) and age >= 0:
        result["age_ms"] = age
    viewport = format_viewport(raw.get("map_viewport"))
    if viewport is not None:
        result["map_viewport"] = viewport
    if raw.get("ok") is not True:
        result["error"] = result.get("status") or "navigation_map_unavailable"
        return result, []
    if raw.get("map_ready") is not True:
        result["error"] = "navigation_map_not_ready"
        return result, []
    if viewport is not None and viewport["status"] != "applied":
        result["error"] = "map_view_" + viewport["status"]
        return result, []
    if raw.get("fresh") is not True or result["age_ms"] is None or result["age_ms"] > FRESHNESS_MS:
        result["error"] = "navigation_map_stale"
        return result, []
    expected = "phone_navigation_screen" if source == "route_screen" else "phone_navigation_map"
    if raw.get("source", expected if source == "route_map" else None) != expected:
        raise MapReadFailure("navigation_view_mismatch")
    if raw.get("coordinate_system") != "gcj02" or raw.get("reference_only") is not True:
        raise MapReadFailure("invalid_map_reference")
    if not result.get("session_id") or "seq" not in result:
        raise MapReadFailure("missing_map_identity")
    width, height = raw.get("width"), raw.get("height")
    if (type(width) is not int or type(height) is not int or not 1 <= width <= 1920
            or not 1 <= height <= 1920 or width * height > 2_000_000):
        raise MapReadFailure("invalid_map_dimensions")
    encoded = raw.get("png_base64")
    if not isinstance(encoded, str) or len(encoded) > (MAX_IMAGE_BYTES + 2) // 3 * 4:
        raise MapReadFailure("invalid_map_image")
    try:
        data = base64.b64decode(encoded, validate=True)
        if len(data) > MAX_IMAGE_BYTES or raw.get("mime_type") != "image/png":
            raise ValueError("invalid image size or format")
        from PIL import Image
        with Image.open(io.BytesIO(data)) as frame:
            if frame.format != "PNG" or frame.size != (width, height):
                raise ValueError("image dimensions mismatch")
            frame.verify()
        with Image.open(io.BytesIO(data)) as frame:
            frame.load()
    except Exception:
        raise MapReadFailure("invalid_map_image") from None
    result.update(ok=True, available=True, fresh=True, width=width, height=height, mime_type="image/png")
    return result, [{"source": source, "data": encoded, "mime_type": "image/png"}]


class PhoneNavigationMapReader:
    def __init__(self, source="route_map"):
        if source not in {"route_map", "route_screen"}:
            raise ValueError("invalid_phone_navigation_view")
        self.source = source

    async def _execute(self, control=None):
        configured = os.getenv("VLN_PHONE_NAVIGATION_MAP_READER")
        reader = (Path(configured).expanduser().resolve() if configured else
                  Path(__file__).resolve().parents[2] / "zixuan.yang-dev" / "phone_gps" / "read_navigation.py")
        python = os.getenv("VLN_PHONE_NAVIGATION_MAP_PYTHON") or sys.executable
        arguments = [python, str(reader), ("--view-request-stdin" if control is not None else
                     "--screen" if self.source == "route_screen" else "--map")]
        serial = os.getenv("PHONE_NAVIGATION_SERIAL")
        if serial:
            arguments.extend(["--serial", serial])
        options = {"stdout": asyncio.subprocess.PIPE, "stderr": asyncio.subprocess.PIPE,
                   "stdin": asyncio.subprocess.PIPE if control is not None else asyncio.subprocess.DEVNULL}
        if os.name == "posix":
            options["start_new_session"] = True
        try:
            process = await asyncio.create_subprocess_exec(*arguments, **options)
        except (OSError, ValueError):
            raise MapReadFailure("map_reader_unavailable") from None

        async def consume(stream, maximum, retain):
            chunks, count = [], 0
            while True:
                chunk = await stream.read(65536)
                if not chunk:
                    return b"".join(chunks)
                count += len(chunk)
                if count > maximum:
                    raise MapReadFailure("map_reader_output_too_large")
                if retain:
                    chunks.append(chunk)

        tasks = [asyncio.create_task(consume(process.stdout, MAX_OUTPUT_BYTES, True)),
                 asyncio.create_task(consume(process.stderr, 65536, False)),
                 asyncio.create_task(process.wait())]
        async def submit():
            process.stdin.write(json.dumps(control, allow_nan=False, ensure_ascii=False).encode("utf-8"))
            await process.stdin.drain()
            process.stdin.close()
        if control is not None:
            tasks.append(asyncio.create_task(submit()))
        collected = asyncio.gather(*tasks)
        try:
            output, _, code, *_ = await asyncio.wait_for(collected, CONTROL_TIMEOUT_SECONDS if control is not None else PROCESS_TIMEOUT_SECONDS)
            try:
                raw = json.loads(output)
            except (ValueError, UnicodeError):
                raise MapReadFailure("invalid_map_response") from None
            if code and (not isinstance(raw, dict) or raw.get("ok") is not False):
                raise MapReadFailure("map_reader_failed")
            return raw
        except asyncio.TimeoutError:
            raise MapReadFailure("map_reader_timeout") from None
        finally:
            # Reap the reader and its ADB child on timeout, cancellation or excess output.
            if os.name == "posix":
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
            elif process.returncode is None:
                try:
                    process.kill()
                except ProcessLookupError:
                    pass
            for task in tasks:
                if not task.done():
                    task.cancel()
            await asyncio.gather(collected, *tasks, return_exceptions=True)
            await process.wait()

    async def read(self):
        try:
            return format_navigation_map(await self._execute(), self.source)
        except MapReadFailure as exc:
            return {**_metadata(self.source), "error": str(exc)}, []

    async def adjust(self, arguments):
        from .codex_tools import validate
        rid = arguments.get("request_id") if isinstance(arguments, dict) else None
        base = {**_metadata(self.source), "request_id": rid, "view_applied": False, "outcome": "not_sent"}
        try:
            validate("set_phone_navigation_view", arguments)
        except Exception:
            return {**base, "error": "invalid_view_request"}, []
        command = {"schema_version": 1, "request_id": rid, "source": self.source,
                   "zoom": arguments.get("zoom", 1), "offset_east_m": arguments.get("offset_east_m", 0),
                   "offset_north_m": arguments.get("offset_north_m", 0)}
        try:
            raw = await self._execute(command)
            if not isinstance(raw, dict):
                raise MapReadFailure("invalid_map_response")
            viewport = format_viewport(raw.get("map_viewport"))
            if raw.get("request_id") != rid:
                raise MapReadFailure("viewport_request_mismatch")
            if viewport is not None and any(viewport.get(key) != command[key] for key in (
                    "request_id", "source", "zoom", "offset_east_m", "offset_north_m")):
                raise MapReadFailure("viewport_request_mismatch")
            if raw.get("ok") is True and (viewport is None or viewport["status"] != "applied" or raw.get("view_applied") is not True):
                raise MapReadFailure("viewport_not_applied")
            data, images = format_navigation_map(raw, self.source)
            data.update(request_id=rid, view_applied=bool(raw.get("view_applied") is True
                        and viewport is not None and viewport["status"] == "applied"),
                        outcome=raw.get("outcome") if raw.get("outcome") in {"applied", "unknown", "rejected", "not_sent"} else "unknown")
            return data, images
        except MapReadFailure as exc:
            return {**base, "outcome": "unknown", "error": str(exc)}, []
