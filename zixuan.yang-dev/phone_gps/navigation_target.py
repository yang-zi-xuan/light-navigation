"""Pure target-command validation and receipt/readback comparison. No I/O."""
from __future__ import annotations

import json
import math
import re
import uuid


MAX_REQUEST_BYTES = 16 * 1024
MAX_RECEIPT_BYTES = 32 * 1024
ID_PATTERN = r"[A-Za-z0-9_-]{1,100}"
STATES = {"idle", "api_key_missing", "waiting_location", "planning", "navigating", "off_route", "arrived", "error", "stopped"}


def _number(value, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("numeric coordinate required")
    try:
        value = float(value)
    except (ValueError, TypeError, OverflowError):
        raise ValueError("coordinate out of range") from None
    if not math.isfinite(value) or value < low or value > high:
        raise ValueError("coordinate out of range")
    return 0.0 if value == 0 else value


def _name(value):
    if not isinstance(value, str) or len(value.encode("utf-16-le")) // 2 > 256:
        raise ValueError("invalid point name")
    # Match Java String.trim exactly; Unicode whitespace need not be trimmed.
    return re.sub(r"^[\x00-\x20]+|[\x00-\x20]+$", "", value)


def safe_id(value):
    if not isinstance(value, str) or re.fullmatch(ID_PATTERN, value) is None:
        raise ValueError("invalid target request ID")
    return value


def point(value, *, require_system=False):
    if not isinstance(value, dict) or set(value) - {"longitude", "latitude", "name", "coordinate_system"}:
        raise ValueError("invalid target point")
    if require_system and "coordinate_system" not in value:
        raise ValueError("point coordinate system required")
    if value.get("coordinate_system", "gcj02") != "gcj02":
        raise ValueError("target points must be GCJ02")
    return {"longitude": _number(value.get("longitude"), -180, 180),
            "latitude": _number(value.get("latitude"), -90, 90),
            "coordinate_system": "gcj02", "name": _name(value.get("name", ""))}


def points(value, *, require_system=False):
    if not isinstance(value, list) or len(value) > 8:
        raise ValueError("at most eight ordered waypoints are supported")
    return [point(item, require_system=require_system) for item in value]


def normalize_request(value, *, allow_clear=True, require_standard=False):
    allowed = {"schema_version", "request_id", "action", "coordinate_system", "destination", "waypoints", "start_navigation"}
    if not isinstance(value, dict) or set(value) - allowed:
        raise ValueError("invalid target command")
    if require_standard and not allowed.issubset(value):
        raise ValueError("complete target payload required")
    version = value.get("schema_version", 1)
    if type(version) is not int or version != 1 or value.get("coordinate_system") != "gcj02":
        raise ValueError("invalid target schema or coordinate system")
    action = value.get("action", "set")
    if action not in ({"set", "clear"} if allow_clear else {"set"}):
        raise ValueError("invalid target action")
    start = value.get("start_navigation", False)
    if type(start) is not bool:
        raise ValueError("start_navigation must be boolean")
    via = points(value.get("waypoints", []))
    if action == "clear":
        if value.get("destination") is not None or via or start:
            raise ValueError("clear cannot include a destination, waypoints or start request")
        destination = None
    else:
        destination = point(value.get("destination"))
    request = {"schema_version": 1, "request_id": safe_id(value["request_id"]) if "request_id" in value else uuid.uuid4().hex,
               "action": action, "coordinate_system": "gcj02", "destination": destination,
               "waypoints": via, "start_navigation": start}
    if len(json.dumps(request, ensure_ascii=False, allow_nan=False).encode("utf-8")) > MAX_REQUEST_BYTES:
        raise ValueError("target command exceeds size limit")
    return request


def _integer(value):
    if type(value) is not int or value < 0:
        raise ValueError("nonnegative integer required")
    return value


def validate_receipt(raw, request_id):
    if not isinstance(raw, dict) or len(json.dumps(raw, ensure_ascii=False, allow_nan=False).encode("utf-8")) > MAX_RECEIPT_BYTES:
        raise ValueError("invalid target receipt")
    if type(raw.get("schema_version")) is not int or raw["schema_version"] != 1 or raw.get("request_id") != safe_id(request_id):
        raise ValueError("receipt schema or identity mismatch")
    digest = raw.get("request_hash")
    if not isinstance(digest, str) or re.fullmatch(r"[a-f0-9]{64}", digest) is None:
        raise ValueError("invalid target content hash")
    if raw.get("coordinate_system") != "gcj02" or raw.get("action") not in {"set", "clear"}:
        raise ValueError("invalid receipt target")
    status = raw.get("status")
    if status not in {"accepted", "rejected", "request_conflict", "unknown"} or type(raw.get("accepted")) is not bool:
        raise ValueError("invalid receipt outcome")
    if raw["accepted"] != (status == "accepted") or type(raw.get("start_requested")) is not bool:
        raise ValueError("contradictory receipt outcome")
    destination = None if raw.get("destination") is None else point(raw["destination"], require_system=True)
    via = points(raw.get("waypoints"), require_system=True)
    if raw["action"] == "set" and destination is None or raw["action"] == "clear" and (destination is not None or via or raw["start_requested"]):
        raise ValueError("invalid receipt destination")
    if raw.get("navigation_state") not in STATES:
        raise ValueError("invalid receipt navigation state")
    session = raw.get("session_id")
    if not isinstance(session, str) or re.fullmatch(r"[A-Za-z0-9_-]{1,128}", session) is None:
        raise ValueError("invalid receipt session")
    # Do not relay arbitrary phone exceptions, URLs or credentials as reasons.
    reasons = {"pending", "accepted", "rejected", "request_conflict", "invalid_request", "storage_unavailable",
               "storage_error", "apply_error", "apply_failed", "unknown", "receipt_write_failed", "invalid_target",
               "pending_application", "receipt_storage_failed", "application_failed", "receipt_unavailable",
               "invalid_payload", "request_id_conflict"}
    reason = raw.get("reason")
    reason = reason if isinstance(reason, str) and reason in reasons else None if reason is None else "phone_rejected"
    return {"schema_version": 1, "request_id": request_id, "request_hash": digest, "action": raw["action"],
            "accepted": raw["accepted"], "status": status, "reason": reason,
            "coordinate_system": "gcj02", "destination": destination, "waypoints": via,
            "start_requested": raw["start_requested"], "navigation_state": raw["navigation_state"], "session_id": session,
            "updated_at_unix_ms": _integer(raw.get("updated_at_unix_ms")),
            "updated_elapsed_realtime_ms": _integer(raw.get("updated_elapsed_realtime_ms")),
            "replayed": raw.get("replayed") is True}


def receipt_matches(request, receipt):
    return (receipt["request_id"] == request["request_id"] and receipt["action"] == request["action"]
            and receipt["coordinate_system"] == request["coordinate_system"]
            and receipt["destination"] == request["destination"] and receipt["waypoints"] == request["waypoints"]
            and receipt["start_requested"] == request["start_navigation"])


def current_target(raw, android_uptime_seconds):
    if (not isinstance(raw, dict) or type(raw.get("schema_version")) is not int or raw["schema_version"] != 1
            or raw.get("source") != "amap_web_walking" or raw.get("state") not in STATES):
        raise ValueError("invalid target readback")
    updated = _integer(raw.get("updated_elapsed_realtime_ms"))
    age = (_number(android_uptime_seconds, 0, 1e15) * 1000 - updated) / 1000
    if age < -.25 or age > 5:
        raise ValueError("target readback is stale")
    request_id = raw.get("target_request_id", "")
    if request_id:
        safe_id(request_id)
    elif request_id != "":
        raise ValueError("invalid current target request ID")
    destination = None if raw.get("destination") is None else point(raw["destination"], require_system=True)
    via = points(raw.get("target_waypoints"), require_system=True)
    session = raw.get("session_id")
    if not isinstance(session, str) or re.fullmatch(r"[A-Za-z0-9_-]{1,128}", session) is None:
        raise ValueError("invalid current session")
    update = raw.get("target_update_status")
    if update not in {None, "accepted", "cleared"}:
        raise ValueError("invalid target update status")
    return {"target_request_id": request_id, "coordinate_system": "gcj02", "destination": destination,
            "waypoints": via, "target_update_status": update, "navigation_state": raw["state"],
            "session_id": session, "snapshot_age_seconds": max(0.0, age)}


def current_target_matches(request, receipt, current):
    return bool(current is not None and current["target_request_id"] == request["request_id"]
                and current["session_id"] == receipt["session_id"] and current["destination"] == request["destination"]
                and current["waypoints"] == request["waypoints"]
                and current["target_update_status"] == ("cleared" if request["action"] == "clear" else "accepted"))
