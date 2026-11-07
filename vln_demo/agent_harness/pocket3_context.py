"""Fixed camera mounting reference and a legacy explicit state-only helper."""
from __future__ import annotations

import asyncio
import json
import time

from .navigation_manual import section

STATE_MARKER = "[Pocket 3 初始云台状态]"
MOUNTING_CONTEXT = section("设备与观测")  # Compatibility alias; one canonical source.

_FIELDS = ("ok", "available", "connected", "valid", "fresh", "stamp_ns", "receive_time_ns",
           "age_ms", "source_age_ms", "angle_reference", "timestamp_source", "roll_deg",
           "zoom_ratio", "error")


async def pocket3_initial_context(sensor_server) -> str:
    try:
        result = await asyncio.wait_for(sensor_server.call_tool("observe_pocket3_state", {}), timeout=2.0)
        blocks = getattr(result, "content", None)
        if blocks is None and isinstance(result, dict):
            blocks = result.get("content", [])
        state = None
        for block in blocks or []:
            text = block.get("text") if isinstance(block, dict) else getattr(block, "text", None)
            if not text:
                continue
            candidate = json.loads(text)
            if isinstance(candidate, dict):
                state = candidate
                break
        if state is None:
            raise ValueError("Pocket 3 state tool returned no state object")
        compact = {key: state[key] for key in _FIELDS if key in state}
        compact.setdefault("ok", False)
        compact["controls"] = {
            axis: {key: descriptor[key] for key in ("value", "minimum", "maximum", "step", "unit", "writable")
                   if key in descriptor}
            for axis in ("pan_deg", "tilt_deg", "zoom_ratio", "zoom_raw")
            if isinstance((descriptor := (state.get("controls") or {}).get(axis)), dict)}
        if getattr(result, "is_error", getattr(result, "isError", False)) or isinstance(result, dict) and result.get("isError"):
            compact.update(ok=False, error=state.get("error") or "Pocket 3 state tool failed")
        # Validate the bounded state projection before adding it to a prompt.
        json.dumps(compact, allow_nan=False)
    except asyncio.CancelledError:
        raise
    except Exception as exc:
        compact = {"ok": False, "available": False, "fresh": False,
                   "error": "Pocket 3 state unavailable: " + type(exc).__name__}
    compact.update(prefetched_at_unix_ns=time.time_ns(), prefetched_at_monotonic_ns=time.monotonic_ns())
    return (STATE_MARKER + "\n" + json.dumps(compact, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
            + "\n[/Pocket 3 初始云台状态]")
