"""Bounded phone-goal submission; no robot bridge, shell, or motion interfaces."""
from __future__ import annotations

import asyncio
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
import uuid

MAX_REQUEST_BYTES = 16 * 1024
MAX_OUTPUT_BYTES = 64 * 1024
PROCESS_TIMEOUT_SECONDS = 18.0
SAFE_ID = r"[A-Za-z0-9_-]{1,100}"
STATES = {"idle", "api_key_missing", "waiting_location", "planning", "navigating", "off_route", "arrived", "error", "stopped"}


class TargetFailure(Exception):
    pass


def _name(value):
    if not isinstance(value, str) or len(value.encode("utf-16-le")) // 2 > 256:
        raise ValueError("invalid name")
    value = "".join(c for c in value if c >= " " and c != "\x7f").strip()
    value = re.sub(r"https?://\S+", "[redacted URL]", value, flags=re.I)
    value = re.sub(r"(?i)(?:api[_ -]?key|web_service_api_key|token|secret)\s*[:=]\s*\S+", "[redacted credential]", value)
    return re.sub(r"(?<![A-Za-z0-9])[a-fA-F0-9]{32}(?![A-Za-z0-9])", "[redacted token]", value)


def _point(value, *, reply=False):
    if not isinstance(value, dict):
        raise ValueError("point required")
    if not reply and set(value) - {"longitude", "latitude", "name"}:
        raise ValueError("unknown point fields")
    if reply and value.get("coordinate_system", "gcj02") != "gcj02":
        raise ValueError("coordinate system mismatch")
    result = {}
    for key, limit in (("longitude", 180), ("latitude", 90)):
        number = value.get(key)
        if type(number) not in (int, float) or not math.isfinite(number) or abs(number) > limit:
            raise ValueError("invalid coordinate")
        result[key] = float(number) if number else 0.0
    result["name"] = _name(value.get("name", ""))
    return result


def normalize_request(arguments):
    if not isinstance(arguments, dict) or set(arguments) - {"coordinate_system", "destination", "waypoints", "start_navigation", "request_id"}:
        raise ValueError("invalid arguments")
    if arguments.get("coordinate_system") != "gcj02":
        raise ValueError("GCJ02 required")
    destination = _point(arguments.get("destination"))
    vias = arguments.get("waypoints", [])
    if not isinstance(vias, list) or len(vias) > 8:
        raise ValueError("too many waypoints")
    start = arguments.get("start_navigation", False)
    if type(start) is not bool:
        raise ValueError("boolean start_navigation required")
    request = arguments.get("request_id", str(uuid.uuid4()))
    if not isinstance(request, str) or not re.fullmatch(SAFE_ID, request):
        raise ValueError("invalid request ID")
    payload = {"schema_version": 1, "request_id": request, "action": "set", "coordinate_system": "gcj02",
               "destination": destination, "waypoints": [_point(p) for p in vias], "start_navigation": start}
    if len(json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")) > MAX_REQUEST_BYTES:
        raise ValueError("request too large")
    return payload


def failure(code, request_id=None, *, outcome="unknown"):
    result = {"ok": False, "accepted": None if outcome == "unknown" else False,
              "confirmed": False, "receipt_received": False, "current_target_matches": False,
              "status": code, "outcome": outcome, "navigation_started": False,
              "message": ("Phone outcome is unknown. Read observe_phone_navigation before retrying; reuse the same request ID only for the identical request."
                          if outcome == "unknown" else "Phone target request was not sent; check configuration and GCJ02 coordinates.")}
    if request_id:
        result["request_id"] = request_id
    return result


def sanitize_result(raw, payload):
    if not isinstance(raw, dict) or raw.get("request_id") != payload["request_id"]:
        raise ValueError("request ID mismatch")
    if (raw.get("action") != "set" or raw.get("coordinate_system") != "gcj02"
            or type(raw.get("start_requested")) is not bool
            or raw["start_requested"] != payload["start_navigation"]
            or _point(raw.get("destination"), reply=True) != payload["destination"]):
        raise ValueError("target semantics mismatch")
    vias = raw.get("waypoints")
    if (not isinstance(vias, list) or len(vias) > 8
            or [_point(p, reply=True) for p in vias] != payload["waypoints"]):
        raise ValueError("ordered waypoints mismatch")
    result = {"request_id": payload["request_id"], "action": "set", "coordinate_system": "gcj02",
              "destination": dict(payload["destination"]), "waypoints": [dict(p) for p in payload["waypoints"]],
              "start_requested": payload["start_navigation"]}
    for key in ("ok", "confirmed", "receipt_received", "current_target_matches", "replayed"):
        value = raw.get(key, False)
        if type(value) is not bool:
            raise ValueError("invalid result flag")
        result[key] = value
    accepted = raw.get("accepted")
    if accepted is not None and type(accepted) is not bool:
        raise ValueError("invalid accepted flag")
    result["accepted"] = accepted
    if result["confirmed"] and not (accepted is True and result["current_target_matches"] and result["receipt_received"]):
        raise ValueError("unconfirmed result")
    if result["ok"] != result["confirmed"]:
        raise ValueError("success does not mean confirmation")
    status, outcome = raw.get("status"), raw.get("outcome")
    if status not in {"accepted", "rejected", "request_conflict", "unknown"} or outcome != status:
        raise ValueError("invalid result outcome")
    if (status == "accepted" and not result["confirmed"]
            or status in {"rejected", "request_conflict"} and accepted is not False
            or status == "unknown" and accepted is False
            or status != "accepted" and result["confirmed"]
            or accepted is True and not result["receipt_received"]):
        raise ValueError("contradictory result outcome")
    # Never copy arbitrary child text, fields, request URLs or diagnostics.
    result.update(status=status, outcome=outcome)
    reason = raw.get("reason")
    if reason in {"ack_timeout", "request_id_reused", "phone_rejected", "current_target_mismatch",
                  "readback_unavailable", "delivery_unknown", "invalid_receipt", "receipt_unavailable",
                  "transport_unavailable", "receipt_storage_failed", "application_failed", "pending_application",
                  "request_id_conflict", "invalid_request"}:
        result["reason"] = reason
    state = raw.get("navigation_state")
    if state in STATES:
        result["navigation_state"] = state
    result["navigation_started"] = bool(result["confirmed"] and state == "navigating" and payload["start_navigation"])
    result["message"] = ("Phone confirmed the target and ordered waypoints. Read observe_phone_navigation for planning/location readiness."
                         if result["confirmed"] else "Phone target is not confirmed; inspect current navigation before retrying.")
    return result


class PhoneNavigationTargetWriter:
    def __init__(self):
        self._lock = asyncio.Lock()

    @staticmethod
    async def _execute(python, reader, payload):
        options = {"stdin": asyncio.subprocess.PIPE, "stdout": asyncio.subprocess.PIPE, "stderr": asyncio.subprocess.PIPE,
                   "limit": MAX_OUTPUT_BYTES + 1}
        if os.name == "posix":
            options["start_new_session"] = True
        elif os.name == "nt":
            import subprocess
            options["creationflags"] = subprocess.CREATE_NO_WINDOW
        arguments = [python, str(reader), "--target-request-stdin"]
        serial = os.getenv("PHONE_NAVIGATION_SERIAL")
        if serial:
            arguments.extend(["--serial", serial])
        try:
            process = await asyncio.create_subprocess_exec(*arguments, **options)
        except (OSError, ValueError):
            raise TargetFailure("writer_unavailable") from None

        async def stream(source, limit, retain):
            chunks, total = [], 0
            while True:
                chunk = await source.read(8192)
                if not chunk:
                    return b"".join(chunks)
                total += len(chunk)
                if total > limit:
                    raise TargetFailure("writer_output_too_large")
                if retain:
                    chunks.append(chunk)

        async def submit():
            data = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
            process.stdin.write(data)
            await process.stdin.drain()
            process.stdin.close()

        async def terminate():
            if os.name == "posix":
                try: os.killpg(process.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError): pass
            elif process.returncode is None:
                try: process.kill()
                except ProcessLookupError: pass
            try: await asyncio.wait_for(process.wait(), 1.0)
            except (asyncio.TimeoutError, ProcessLookupError): pass

        tasks = [asyncio.create_task(submit()), asyncio.create_task(stream(process.stdout, MAX_OUTPUT_BYTES, True)),
                 asyncio.create_task(stream(process.stderr, 16384, False)), asyncio.create_task(process.wait())]
        try:
            _, output, _, code = await asyncio.wait_for(asyncio.gather(*tasks), PROCESS_TIMEOUT_SECONDS)
            if code not in (0, 1):
                raise TargetFailure("writer_failed")
            value = json.loads(output.decode("utf-8", errors="strict"))
            if not isinstance(value, dict):
                raise ValueError("object required")
            return value
        except BaseException as error:
            for task in tasks: task.cancel()
            await terminate()
            await asyncio.gather(*tasks, return_exceptions=True)
            if isinstance(error, asyncio.CancelledError): raise
            if isinstance(error, asyncio.TimeoutError): raise TargetFailure("writer_timeout") from None
            if isinstance(error, TargetFailure): raise
            raise TargetFailure("invalid_writer_response") from None

    async def send(self, arguments, settings):
        if not getattr(settings, "phone_navigation_target_enabled", True):
            return failure("disabled", outcome="not_sent")
        try:
            payload = normalize_request(arguments)
        except (ValueError, TypeError, OverflowError):
            return failure("invalid_arguments", outcome="not_sent")
        configured = getattr(settings, "phone_navigation_target_reader", "")
        reader = (Path(configured).expanduser().resolve() if configured else
                  Path(__file__).resolve().parents[2] / "zixuan.yang-dev" / "phone_gps" / "read_navigation.py")
        if not reader.is_file():
            return failure("writer_missing", payload["request_id"], outcome="not_sent")
        python = getattr(settings, "phone_navigation_target_python", "") or sys.executable
        async with self._lock:
            try:
                raw = await self._execute(python, reader, payload)
                return sanitize_result(raw, payload)
            except TargetFailure as error:
                return failure(str(error), payload["request_id"])
            except (ValueError, TypeError, OverflowError):
                return failure("invalid_writer_response", payload["request_id"])
