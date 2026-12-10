#!/usr/bin/env python3
"""Read Android walking-navigation telemetry; control only on explicit request.

This module never publishes movement commands. Reading does not install the
helper, open an activity, request a route, or interrupt the GPS/camera reader.
"""
from __future__ import annotations

import argparse
import base64
import binascii
import copy
import json
import math
from pathlib import Path
import re
import shlex
import subprocess
import struct
import sys
import time
import uuid
from typing import Optional

try:
    from phone_gps import coarse_location as coarse_module
except ImportError:
    # Direct script and importlib-based offline tests use the same trusted
    # sibling module; telemetry never selects an executable/module path.
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import coarse_location as coarse_module

try:
    from phone_gps import navigation_target as target_module
except ImportError:
    import navigation_target as target_module

try:
    from phone_gps import navigation_viewport as viewport_module
except ImportError:
    import navigation_viewport as viewport_module

try:
    from phone_gps import navigation_app
except ImportError:
    import navigation_app

PACKAGE = navigation_app.selected()
ACTIVITY = navigation_app.activity(PACKAGE)
MAX_ROUTE_BYTES = 8 * 1024 * 1024
MAX_MAP_BYTES = 6 * 1024 * 1024
STATES = {"idle", "api_key_missing", "waiting_location", "planning", "navigating",
          "off_route", "arrived", "error", "stopped"}
MESSAGES = {
    "idle": "Navigation is idle", "api_key_missing": "AMap Web API key and security code are not configured",
    "waiting_location": "Waiting for a fresh phone location", "planning": "Planning walking route",
    "navigating": "Walking navigation is active", "off_route": "Phone is off the walking route",
    "arrived": "Destination reached", "error": "Phone navigation reported an error",
    "stopped": "Navigation is stopped", "missing_state": "Open the phone navigation screen to create a snapshot",
    "disconnected": "Phone is disconnected or ADB authorization is unavailable",
    "unavailable": "Phone navigation snapshot is unavailable; check helper installation and ADB access",
    "invalid": "Phone navigation snapshot failed validation", "stale": "Phone navigation snapshot is stale",
    "stale_location": "Phone navigation position is stale", "poor_accuracy": "Phone location accuracy is insufficient",
    "mock_location": "Mock phone location cannot be used for navigation",
    "incomplete": "Phone navigation does not contain a complete route and location",
}


class NavigationError(RuntimeError):
    def __init__(self, status: str):
        self.status = status
        super().__init__(MESSAGES.get(status, MESSAGES["unavailable"]))


def _run(args, *, input_text=None, timeout=5.0):
    # Never include raw adb stdout/stderr in exceptions: Android errors can
    # contain request URLs, and configuration stdin contains the API key.
    try:
        return subprocess.run(args, input=input_text, text=True, encoding="utf-8",
                              capture_output=True, timeout=timeout)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise NavigationError("disconnected") from error


def find_serial(requested: Optional[str] = None) -> str:
    result = _run(["adb", "devices"])
    if result.returncode:
        raise NavigationError("disconnected")
    devices = [line.split()[0] for line in result.stdout.splitlines()
               if len(line.split()) >= 2 and line.split()[1] == "device"
               and not line.startswith("emulator-")]
    if requested:
        if requested not in devices:
            raise NavigationError("disconnected")
        return requested
    if len(devices) != 1:
        raise NavigationError("disconnected")
    return devices[0]


def _shell(serial, arguments, *, input_text=None):
    # adb joins remote arguments into a shell command. Quote each argument,
    # including destination names, before passing the single remote command.
    return _run(["adb", "-s", serial, "shell", shlex.join(arguments)], input_text=input_text)


def _number(value, *, minimum=0.0, maximum=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("number required")
    value = float(value)
    if not math.isfinite(value) or value < minimum or (maximum is not None and value > maximum):
        raise ValueError("number out of range")
    return value


def _integer(value, *, minimum=0):
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ValueError("integer required")
    return value


def _text(value, limit=512):
    if not isinstance(value, str):
        raise ValueError("string required")
    value = "".join(ch for ch in value if ch >= " " and ch != "\x7f")[:limit]
    # Do not pass credential-like text or HTTP request URLs through telemetry.
    value = re.sub(r"https?://\S+", "[redacted URL]", value, flags=re.I)
    value = re.sub(r"(?i)(?:api[_ -]?key|web_service_api_key|token|secret)\s*[:=]\s*\S+",
                   "[redacted credential]", value)
    return re.sub(r"(?<![a-zA-Z0-9])[a-fA-F0-9]{32}(?![a-zA-Z0-9])", "[redacted token]", value)


def _coordinates(value, system):
    if not isinstance(value, dict) or value.get("coordinate_system") != system:
        raise ValueError("coordinate system mismatch")
    return {"longitude": _number(value.get("longitude"), minimum=-180, maximum=180),
            "latitude": _number(value.get("latitude"), minimum=-90, maximum=90),
            "coordinate_system": system}


def _route_guidance(navigation, state):
    if not isinstance(navigation, dict):
        raise ValueError("navigation object required")
    clean = {key: _text(navigation.get(key, ""), 512)
             for key in ("instruction", "road", "action", "assistant_action")}
    for key in ("distance_to_destination_m", "off_route_distance_m"):
        clean[key] = _number(navigation.get(key))
    clean["step_count"] = _integer(navigation.get("step_count"), minimum=1)
    waypoint = navigation.get("next_waypoint")
    clean["next_waypoint"] = None if waypoint is None else _coordinates(waypoint, "gcj02")
    on_road_metrics = ("remaining_distance_m", "remaining_duration_s", "distance_to_next_turn_m")
    if navigation.get("phase") == "approaching_route":
        if state != "navigating" or waypoint is None or not clean["instruction"]:
            raise ValueError("missing walking route entry")
        if any(navigation.get(key) is not None for key in ("step_index", *on_road_metrics)):
            raise ValueError("route entry cannot identify an active road segment")
        bearing = _number(navigation.get("entry_bearing_deg"))
        if bearing >= 360:
            raise ValueError("invalid route entry bearing")
        clean.update(phase="approaching_route", entry_bearing_deg=bearing,
                     entry_distance_m=_number(navigation.get("entry_distance_m")), step_index=None)
        clean.update(dict.fromkeys(on_road_metrics))
    else:
        if navigation.get("phase") not in (None, "on_route"):
            raise ValueError("unknown walking phase")
        for key in on_road_metrics:
            clean[key] = _number(navigation.get(key))
        clean["step_index"] = _integer(navigation.get("step_index"))
        if clean["step_index"] >= clean["step_count"]:
            raise ValueError("invalid route step")
        next_index = navigation.get("next_step_index")
        if (type(next_index) is int and next_index == clean["step_index"] + 1
                and next_index < clean["step_count"]):
            clean["next_step_index"] = next_index
            text = navigation.get("next_step_instruction")
            if isinstance(text, str) and text:
                clean["next_step_instruction"] = _text(text[:512], 512)
            bearing = navigation.get("next_step_bearing_deg")
            if type(bearing) in (int, float) and 0 <= bearing < 360:
                clean["next_step_bearing_deg"] = bearing
    return clean


def failure_snapshot(status: str) -> dict:
    return {"schema_version": 1, "source": "amap_web_walking", "status": status,
            "state": "error", "navigable": False, "ok": False, "fresh": False,
            "message": MESSAGES.get(status, MESSAGES["unavailable"]),
            "location": None, "map_location": None, "destination": None, "navigation": None,
            "snapshot_age_seconds": None, "effective_location_age_seconds": None,
            "read_at_unix_ms": int(time.time() * 1000)}


def _sanitize_navigation_snapshot(raw, android_uptime_seconds, *, max_snapshot_age_seconds=5.0,
                      max_location_age_seconds=5.0, max_accuracy_m=50.0) -> dict:
    """Validate and whitelist a snapshot, using Android's monotonic clock.

    File age is added to the position age measured at snapshot creation. No
    caller can turn stale, malformed, mock, or inaccurate data into guidance.
    """
    limits = (max_snapshot_age_seconds, max_location_age_seconds, max_accuracy_m)
    if any(not math.isfinite(float(x)) or float(x) <= 0 for x in limits):
        raise ValueError("navigation limits must be finite and positive")
    try:
        if not isinstance(raw, dict) or type(raw.get("schema_version")) is not int or raw["schema_version"] != 1:
            raise ValueError("schema mismatch")
        if raw.get("source") != "amap_web_walking" or raw.get("state") not in STATES:
            raise ValueError("source or state mismatch")
        updated = _integer(raw.get("updated_elapsed_realtime_ms"))
        uptime_ms = _number(android_uptime_seconds) * 1000
        age = (uptime_ms - updated) / 1000
        if age < -0.25:
            raise ValueError("snapshot from a different boot or future monotonic clock")
        age = max(0.0, age)
        result = {
            "schema_version": 1, "source": "amap_web_walking", "session_id": _text(raw.get("session_id", ""), 128),
            "seq": _integer(raw.get("seq")), "updated_at_unix_ms": _integer(raw.get("updated_at_unix_ms")),
            "updated_elapsed_realtime_ms": updated, "state": raw["state"], "status": raw["state"],
            "message": MESSAGES[raw["state"]], "navigable": False, "ok": False, "fresh": False,
            "location": None, "map_location": None, "destination": None, "navigation": None,
            "snapshot_age_seconds": age, "effective_location_age_seconds": None,
            "read_at_unix_ms": int(time.time() * 1000),
        }
        if raw["state"] == "off_route" and isinstance(raw.get("message"), str):
            # The phone reports its route match in one of two fixed status messages.
            # Expose measurements only; keep arbitrary device text out of tool replies.
            message = raw["message"]
            distance = re.fullmatch(r"偏离路线约 ([0-9]{1,8}) 米，等待重新规划", message)
            if distance:
                result["off_route_distance_m"] = int(distance.group(1))
            elif message == "当前位置明显退离路线进度，等待重新规划":
                result["off_route_reversed"] = True
        code = raw.get("error_code")
        if (isinstance(code, (str, int)) and not isinstance(code, bool)
                and re.fullmatch(r"[A-Za-z0-9_-]{1,40}", str(code)) and _text(str(code)) == str(code)):
            result["error_code"] = str(code)
        # Compact identifiers let consumers correlate guidance with a saved
        # route without sending the full history/geometry to the model.
        for key, pattern in (("route_id", r"[A-Za-z0-9_-]{1,100}"),
                             ("route_version", r"[a-f0-9]{64}")):
            value = raw.get(key)
            if isinstance(value, str) and re.fullmatch(pattern, value):
                result[key] = value
        if type(raw.get("route_saved")) is bool:
            result["route_saved"] = raw["route_saved"]
        if isinstance(raw.get("route_name"), str):
            result["route_name"] = _text(raw["route_name"], 256)
        count = raw.get("planning_waypoint_count")
        if type(count) is int and 0 <= count <= 8:
            result["planning_waypoint_count"] = count
        target_id = raw.get("target_request_id")
        if isinstance(target_id, str) and (not target_id or re.fullmatch(target_module.ID_PATTERN, target_id)):
            result["target_request_id"] = target_id
        if "target_waypoints" in raw:
            try:
                result["target_waypoints"] = target_module.points(raw["target_waypoints"], require_system=True)
            except (ValueError, TypeError, OverflowError):
                result["target_waypoints"] = None
        if isinstance(raw.get("target_update_status"), str) and raw["target_update_status"] in {"accepted", "cleared"}:
            result["target_update_status"] = raw["target_update_status"]
        location = raw.get("location")
        if location is not None:
            clean = _coordinates(location, "wgs84")
            accuracy = location.get("accuracy_m")
            clean.update(accuracy_m=None if accuracy is None else _number(accuracy),
                         age_ms=_number(location.get("age_ms")), provider=_text(location.get("provider", ""), 32))
            if not isinstance(location.get("is_mock"), bool):
                raise ValueError("mock flag required")
            clean["is_mock"] = location["is_mock"]
            result["location"] = clean
            result["effective_location_age_seconds"] = clean["age_ms"] / 1000 + age
        map_location = raw.get("map_location")
        if map_location is not None:
            clean = _coordinates(map_location, "gcj02")
            clean["age_ms"] = _number(map_location.get("age_ms"))
            if map_location.get("provider") in ("gps", "network", "fused"):
                clean["provider"] = map_location["provider"]
            if map_location.get("accuracy_m") is not None:
                clean["accuracy_m"] = _number(map_location["accuracy_m"])
            result["map_location"] = clean
        destination = raw.get("destination")
        if destination is not None:
            clean = _coordinates(destination, "gcj02")
            clean["name"] = _text(destination.get("name", ""), 256)
            result["destination"] = clean
        navigation = raw.get("navigation")
        clean = None if navigation is None else _route_guidance(navigation, raw["state"])
        loc = result["location"]
        mapped = result["map_location"]
        result["fresh"] = bool(age <= max_snapshot_age_seconds and loc is not None and mapped is not None
                               and result["effective_location_age_seconds"] <= max_location_age_seconds
                               and mapped["age_ms"] / 1000 + age <= max_location_age_seconds)
        status = raw["state"]
        if age > max_snapshot_age_seconds:
            status = "stale"
        elif raw["state"] in {"navigating", "arrived"}:
            if loc is None or mapped is None or result["destination"] is None or clean is None:
                status = "incomplete"
            elif loc["is_mock"]:
                status = "mock_location"
            elif loc["accuracy_m"] is None or loc["accuracy_m"] > max_accuracy_m:
                status = "poor_accuracy"
            elif (result["effective_location_age_seconds"] > max_location_age_seconds
                  or mapped["age_ms"] / 1000 + age > max_location_age_seconds):
                status = "stale_location"
            else:
                status = "ok"
                result["navigable"] = raw["state"] == "navigating"
                result["ok"] = True
                result["navigation"] = clean
        result["status"] = status
        result["message"] = MESSAGES[raw["state"]] if status == "ok" else MESSAGES[status]
        return result
    except (ValueError, TypeError, KeyError, OverflowError):
        return failure_snapshot("invalid")


def _read_compass(raw, uptime_seconds):
    """Age the Android rear-camera heading in the sensor's CLOCK_BOOTTIME domain."""
    if not isinstance(raw, dict) or raw.get("axis") != "rear_camera":
        return None
    reference = raw.get("reference")
    if reference not in ("true_north", "magnetic_north"):
        return None
    try:
        angle = _number(raw.get("heading_deg"))
        accuracy = _integer(raw.get("accuracy"))
        age = _number(uptime_seconds) - _number(raw.get("sample_elapsed_realtime_ms")) / 1000.0
    except (ValueError, TypeError, OverflowError):
        return None
    if angle >= 360 or accuracy not in (1, 2, 3) or age < -0.25:
        return None
    return {"heading_deg": angle, "reference": reference, "axis": "rear_camera",
            "accuracy": accuracy, "age_seconds": max(0.0, age)}


def sanitize_snapshot(raw, android_uptime_seconds, *, max_snapshot_age_seconds=5.0,
                      max_location_age_seconds=5.0, max_accuracy_m=50.0, coarse_enabled=None):
    result = _sanitize_navigation_snapshot(raw, android_uptime_seconds,
                                           max_snapshot_age_seconds=max_snapshot_age_seconds,
                                           max_location_age_seconds=max_location_age_seconds, max_accuracy_m=max_accuracy_m)
    compass = _read_compass(raw.get("compass"), android_uptime_seconds) if isinstance(raw, dict) else None
    if compass is not None:
        result["compass"] = compass
    coarse = raw.get("coarse_location") if isinstance(raw, dict) else None
    result["coarse_location"] = (coarse_module.failure_snapshot("unavailable") if coarse is None and coarse_enabled is not False
                                 else coarse_module.sanitize_snapshot(coarse, android_uptime_seconds, enabled=coarse_enabled))
    return result


def age_snapshot(snapshot: dict, elapsed_seconds: float, *, max_snapshot_age_seconds=5.0,
                 max_location_age_seconds=5.0) -> dict:
    """Expire a previously sanitized snapshot while a transport read is pending."""
    result = copy.deepcopy(snapshot)
    elapsed_seconds = _number(elapsed_seconds)
    age = result.get("snapshot_age_seconds")
    position_age = result.get("effective_location_age_seconds")
    if age is not None:
        result["snapshot_age_seconds"] = age + elapsed_seconds
    if position_age is not None:
        result["effective_location_age_seconds"] = position_age + elapsed_seconds
    mapped = result.get("map_location")
    map_age = None if not mapped or age is None else mapped["age_ms"] / 1000 + age + elapsed_seconds
    result["fresh"] = bool(age is not None and age + elapsed_seconds <= max_snapshot_age_seconds
                           and position_age is not None and position_age + elapsed_seconds <= max_location_age_seconds
                           and map_age is not None and map_age <= max_location_age_seconds)
    status = None
    if age is not None and age + elapsed_seconds > max_snapshot_age_seconds:
        status = "stale"
    elif result.get("ok") and not result["fresh"]:
        status = "stale_location"
    if status:
        result.update(status=status, message=MESSAGES[status], navigable=False, ok=False, navigation=None)
    if "compass" in result:
        result["compass"]["age_seconds"] += elapsed_seconds
    if "coarse_location" in result:
        result["coarse_location"] = coarse_module.age_snapshot(result["coarse_location"], elapsed_seconds)
    return result


def read_navigation(serial: Optional[str] = None, **limits) -> dict:
    """Read existing app-private state; do not install or launch the helper."""
    try:
        serial = find_serial(serial)
        started = time.monotonic()
        state = _shell(serial, ["run-as", PACKAGE, "cat", "files/navigation.json"])
        if state.returncode:
            # Classify only fixed diagnostics; do not return Android text.
            status = "missing_state" if "No such file" in state.stderr else "unavailable"
            return failure_snapshot(status)
        if len(state.stdout) > 256 * 1024:
            return failure_snapshot("invalid")
        uptime_started = time.monotonic()
        uptime = _shell(serial, ["cat", "/proc/uptime"])
        if uptime.returncode:
            return failure_snapshot("unavailable")
        raw = json.loads(state.stdout)
        # Count the entire uptime round trip conservatively, including any
        # transport delay after the phone sampled its monotonic clock.
        phone_now = float(uptime.stdout.split()[0]) + time.monotonic() - uptime_started
        result = sanitize_snapshot(raw, phone_now, **limits)
        result["read_duration_seconds"] = time.monotonic() - started
        return result
    except NavigationError as error:
        return failure_snapshot(error.status)
    except (ValueError, TypeError, IndexError, OverflowError):
        return failure_snapshot("invalid")


def _map_failure(status, *, view="map"):
    return {"ok": False, "fresh": False, "map_ready": False, "available": False,
            "source": "phone_navigation_" + view, "status": status, "error": status,
            "coordinate_system": "gcj02", "reference_only": True, "navigable": False}


def sanitize_navigation_map(raw, current, android_uptime_seconds, *, max_age_seconds=5.0, view="map"):
    """Validate one atomically paired map image and its original navigation snapshot."""
    if view not in {"map", "screen"}:
        raise ValueError("unsupported navigation image view")
    source = "phone_navigation_" + view
    def failure(status):
        result = _map_failure(status, view=view)
        # A failed image read still exposes the current display receipt, never
        # the old PNG. This lets callers resolve an uncertain view request.
        try:
            viewport = viewport_module.sanitize(current.get("map_viewport")) if isinstance(current, dict) else None
            if viewport is not None:
                result["map_viewport"] = viewport
        except (ValueError, TypeError, OverflowError):
            pass
        return result
    try:
        if isinstance(current, dict) and current.get("map_capture_supported") is False:
            return failure("map_capture_unsupported")
        if raw is None:
            return failure("map_unavailable")
        if (not isinstance(raw, dict) or type(raw.get("schema_version")) is not int
                or raw["schema_version"] != 1 or raw.get("source") != source
                or raw.get("mime_type") != "image/png" or raw.get("coordinate_system") != "gcj02"
                or raw.get("reference_only") is not True or raw.get("map_ready") is not True):
            raise ValueError("invalid envelope")
        navigation = raw.get("navigation_snapshot")
        if not isinstance(navigation, dict) or not isinstance(current, dict):
            raise ValueError("missing navigation binding")
        if current.get("map_view_ready") is not True:
            return failure("map_not_ready")
        if current.get("map_view_visible") is not True:
            return failure("map_not_visible")
        for key in ("session_id", "target_request_id", "route_id", "route_version", "state", "destination", "target_waypoints"):
            if navigation.get(key, "") != current.get(key, ""):
                return failure("map_context_changed")
        for key in ("map_view_generation", "map_route_generation"):
            if _integer(navigation.get(key)) != _integer(current.get(key)):
                return failure("map_context_changed")
        viewport = viewport_module.sanitize(navigation.get("map_viewport"))
        current_viewport = viewport_module.sanitize(current.get("map_viewport"))
        if viewport != current_viewport:
            return failure("map_context_changed")
        if viewport is not None and viewport["status"] != "applied":
            return failure("map_view_" + viewport["status"])
        # Sequence may advance between the two reads; the picture keeps its own
        # original seq and location rather than being relabelled as a newer frame.
        session = navigation.get("session_id")
        if not isinstance(session, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", session):
            raise ValueError("invalid session")
        seq = _integer(navigation.get("seq"))
        if _integer(current.get("seq")) < seq:
            return failure("map_context_changed")
        now = _number(android_uptime_seconds)
        age = now - _integer(raw.get("captured_elapsed_realtime_ms")) / 1000.0
        if age < 0 or age > max_age_seconds:
            return failure("map_stale")
        if (now - _integer(navigation.get("updated_elapsed_realtime_ms")) / 1000.0 > max_age_seconds
                or now - _integer(current.get("updated_elapsed_realtime_ms")) / 1000.0 > max_age_seconds):
            return failure("map_stale")
        width, height = _integer(raw.get("width"), minimum=1), _integer(raw.get("height"), minimum=1)
        if max(width, height) > (1920 if view == "screen" else 960) or width * height > 2_000_000:
            raise ValueError("oversized image")
        encoded = raw.get("png_base64")
        if not isinstance(encoded, str) or len(encoded) > MAX_MAP_BYTES:
            raise ValueError("invalid image")
        image = base64.b64decode(encoded, validate=True)
        if (len(image) < 33 or len(image) > 4 * 1024 * 1024 or image[:8] != b"\x89PNG\r\n\x1a\n"
                or image[12:16] != b"IHDR" or struct.unpack(">II", image[16:24]) != (width, height)):
            raise ValueError("image dimensions mismatch")
        clean = sanitize_snapshot(navigation, now)
        current_clean = sanitize_snapshot(current, now)
        if clean["status"] == "invalid" or current_clean["status"] == "invalid":
            return failure("map_invalid")
        result = {"ok": True, "fresh": True, "map_ready": True, "available": True,
                  "source": source, "status": "ok", "reference_only": True,
                  "coordinate_system": "gcj02", "mime_type": "image/png", "png_base64": encoded,
                  "width": width, "height": height, "age_ms": round(age * 1000, 2),
                  "session_id": session, "seq": seq, "state": clean["state"],
                  "navigable": bool(clean["navigable"] and current_clean["navigable"]),
                  "navigation_ok": bool(clean["ok"] and current_clean["ok"]),
                  "navigation_status": current_clean["status"],
                  "location": clean.get("location"), "map_location": clean.get("map_location"),
                  "destination": clean.get("destination"), "navigation": clean.get("navigation")}
        if viewport is not None:
            result["map_viewport"] = viewport
        for key in ("target_request_id", "route_id", "route_version", "route_name"):
            if key in clean:
                result[key] = clean[key]
        if not result["navigation_ok"]:
            result["navigation"] = None
        return result
    except (ValueError, TypeError, OverflowError, binascii.Error, struct.error):
        return failure("map_invalid")


def read_navigation_map(serial: Optional[str] = None, *, max_age_seconds=5.0) -> dict:
    """Read existing map pixels only, without installing or launching an app."""
    return _read_navigation_image(serial, max_age_seconds=max_age_seconds, view="map")


def read_navigation_screen(serial: Optional[str] = None, *, max_age_seconds=5.0) -> dict:
    """Read the existing navigation-panel image, excluding settings and system bars."""
    return _read_navigation_image(serial, max_age_seconds=max_age_seconds, view="screen")


def _read_navigation_image(serial, *, max_age_seconds, view):
    if view not in {"map", "screen"}:
        raise ValueError("unsupported navigation image view")
    def failure(status):
        return _map_failure(status, view=view)
    try:
        serial = find_serial(serial)
        # Each app file is published with rename. The PNG and its own metadata
        # are in one file; current navigation only checks session/target changes.
        script = ('test -f files/navigation.json && printf \'{"map":\' && '
                  'if test -f files/navigation_' + view + '.json; then cat files/navigation_' + view + '.json; else printf null; fi && '
                  'printf \',"current":\' && cat files/navigation.json && printf \'}\'')
        state = _shell(serial, ["run-as", PACKAGE, "sh", "-c", script])
        if state.returncode:
            return failure("map_unavailable")
        if len(state.stdout.encode("utf-8")) > MAX_MAP_BYTES:
            return failure("map_invalid")
        uptime_started = time.monotonic()
        uptime = _shell(serial, ["cat", "/proc/uptime"])
        if uptime.returncode:
            return failure("map_unavailable")
        phone_now = float(uptime.stdout.split()[0]) + time.monotonic() - uptime_started
        value = json.loads(state.stdout)
        return sanitize_navigation_map(value.get("map"), value.get("current"), phone_now,
                                       max_age_seconds=max_age_seconds, view=view)
    except NavigationError as error:
        return failure(error.status)
    except (ValueError, TypeError, IndexError, OverflowError, AttributeError):
        return failure("map_invalid")


def configure_key(serial: str, key_file) -> dict:
    """Copy a Web Service key via stdin, atomically, into private app storage."""
    try:
        path = Path(key_file).expanduser()
        if path.stat().st_size > 16384:
            raise ValueError("key file is too large")
        key = path.read_text(encoding="utf-8-sig").strip()
        if key.startswith("{"):
            key = json.loads(key).get("web_service_api_key")
        if not isinstance(key, str) or not re.fullmatch(r"[A-Za-z0-9._-]{8,256}", key):
            raise ValueError("invalid key")
    except (OSError, ValueError, AttributeError):
        raise ValueError("Key file must contain a Web Service key or JSON web_service_api_key") from None
    script = ("umask 077; mkdir -p files && cat > files/amap_config.json.tmp && "
              "chmod 600 files/amap_config.json.tmp && mv files/amap_config.json.tmp files/amap_config.json")
    result = _shell(serial, ["run-as", PACKAGE, "sh", "-c", script],
                    input_text=json.dumps({"web_service_api_key": key}) + "\n")
    if result.returncode:
        raise NavigationError("unavailable")
    return {"status": "configured", "message": "Web Service key saved to app-private storage"}


def configure_web_key(serial: str, key_file) -> dict:
    """Configure the JS API key/security pair using stdin and private files."""
    try:
        path = Path(key_file).expanduser()
        if path.stat().st_size > 16384:
            raise ValueError("key file is too large")
        raw = json.loads(path.read_text(encoding="utf-8-sig"))
        key, security = raw.get("web_api_key"), raw.get("security_js_code")
        if not all(isinstance(value, str) and re.fullmatch(r"[A-Za-z0-9._-]{8,256}", value)
                   for value in (key, security)):
            raise ValueError("invalid web credentials")
    except (OSError, ValueError, AttributeError):
        raise ValueError("Key file must be JSON with web_api_key and security_js_code") from None
    script = ("umask 077; mkdir -p files && cat > files/amap_web_config.json.tmp && "
              "chmod 600 files/amap_web_config.json.tmp && mv files/amap_web_config.json.tmp files/amap_web_config.json")
    result = _shell(serial, ["run-as", PACKAGE, "sh", "-c", script],
                    input_text=json.dumps({"web_api_key": key, "security_js_code": security}) + "\n")
    if result.returncode:
        raise NavigationError("unavailable")
    return {"status": "configured", "message": "Web map and navigation credentials saved to app-private storage"}


def configure_coarse_location(serial, *, enabled=None, provider=None):
    """Explicit private configuration + reload Intent; observers never call this."""
    if enabled is not None and type(enabled) is not bool:
        raise ValueError("coarse enabled must be boolean")
    if provider is not None and (not isinstance(provider, str) or not re.fullmatch(coarse_module.PROVIDER_ID_PATTERN, provider) or provider == "ip"):
        raise ValueError("invalid coarse provider ID")
    config = {"enabled": True, "provider": "system", "max_location_age_ms": 30000,
              "max_accuracy_m": 200, "bearing_min_distance_accuracy_ratio": 3}
    previous = _shell(serial, ["run-as", PACKAGE, "cat", "files/coarse_location_config.json"])
    if not previous.returncode and len(previous.stdout) <= 4096:
        try:
            raw = json.loads(previous.stdout)
            if type(raw.get("enabled")) is bool:
                config["enabled"] = raw["enabled"]
            old_provider = raw.get("provider")
            if isinstance(old_provider, str) and re.fullmatch(coarse_module.PROVIDER_ID_PATTERN, old_provider) and old_provider != "ip":
                config["provider"] = old_provider
            for key, low, high in (("max_location_age_ms", 1000, 30000), ("max_accuracy_m", 1, 200),
                                  ("bearing_min_distance_accuracy_ratio", 3, 20)):
                value = raw.get(key)
                if (type(value) in (int, float) and math.isfinite(value) and low <= value <= high
                        and (key != "max_location_age_ms" or value == int(value))):
                    config[key] = value
        except (ValueError, TypeError, AttributeError):
            pass
    if enabled is not None:
        config["enabled"] = enabled
    if provider is not None:
        config["provider"] = provider
    script = ("umask 077; mkdir -p files && cat > files/coarse_location_config.json.tmp && "
              "chmod 600 files/coarse_location_config.json.tmp && "
              "mv files/coarse_location_config.json.tmp files/coarse_location_config.json")
    written = _shell(serial, ["run-as", PACKAGE, "sh", "-c", script], input_text=json.dumps(config) + "\n")
    if written.returncode:
        raise NavigationError("unavailable")
    reload_result = _shell(serial, ["am", "start", "-n", ACTIVITY, "--es", "coarse_action", "reload"])
    if reload_result.returncode or "Error:" in reload_result.stdout or "Exception" in reload_result.stderr:
        raise NavigationError("unavailable")
    return {"status": "configured", "coarse_location": config,
            "message": "Coarse location configuration saved; phone reload requested; strict navigation unchanged"}


def _waypoints(value):
    if isinstance(value, str):
        value = json.loads(value)
    if not isinstance(value, list) or len(value) > 8:
        raise ValueError("waypoints must be a JSON list of at most eight [longitude,latitude] pairs")
    result = []
    for point in value:
        if not isinstance(point, list) or len(point) != 2:
            raise ValueError("waypoint must be [longitude,latitude]")
        result.append([_number(point[0], minimum=-180, maximum=180),
                       _number(point[1], minimum=-90, maximum=90)])
    return result


def _route_id(value):
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,100}", value):
        raise ValueError("invalid route identifier")
    return value


def _private_json(serial, path, *, missing=None, limit=MAX_ROUTE_BYTES):
    result = _shell(serial, ["run-as", PACKAGE, "cat", "files/" + path])
    if result.returncode:
        if missing is not None and "No such file" in result.stderr:
            return missing
        raise NavigationError("unavailable")
    if len(result.stdout.encode("utf-8")) > limit:
        raise ValueError("route file is too large")
    return json.loads(result.stdout)


def list_routes(serial: str) -> dict:
    """Read saved route summaries without opening or changing navigation."""
    routes = _private_json(serial, "route_index.json", missing=[])
    if not isinstance(routes, list) or len(routes) > 100:
        raise ValueError("invalid route index")
    summaries = []
    for route in routes:
        if not isinstance(route, dict):
            raise ValueError("invalid route summary")
        summary = {"route_id": _route_id(route.get("route_id")),
                   "name": _text(route.get("name", ""), 256)}
        version = route.get("route_version")
        if not isinstance(version, str) or not re.fullmatch(r"[a-f0-9]{64}", version):
            raise ValueError("invalid route version")
        summary.update(route_version=version, created_at_unix_ms=_integer(route.get("created_at_unix_ms")),
                       distance_m=_number(route.get("distance_m")), duration_s=_number(route.get("duration_s")),
                       destination=_waypoints([route.get("destination")])[0],
                       waypoints=_waypoints(route.get("waypoints", [])))
        summaries.append(summary)
    return {"status": "ok", "coordinate_system": "gcj02", "routes": summaries}


def export_route(serial: str, route_id: str) -> dict:
    """Read one app-private saved route for an explicit export."""
    route = _private_json(serial, "routes/" + _route_id(route_id) + ".json")
    if (not isinstance(route, dict) or route.get("route_id") != route_id
            or route.get("coordinate_system") != "gcj02" or not isinstance(route.get("walking"), dict)):
        raise ValueError("invalid saved route")
    # The phone serializes only known route fields. Do not export unrelated
    # private config even if a malformed file has been substituted.
    allowed = ("schema_version", "route_id", "route_version", "name", "created_at_unix_ms",
               "coordinate_system", "origin", "destination", "waypoints", "walking", "amap_route")
    return {key: route[key] for key in allowed if key in route}


def route_action(serial: str, action: str, *, route_id=None, import_file=None, name="") -> dict:
    """Run an explicit history action and wait for its matching phone receipt."""
    if action not in {"load", "delete", "import"}:
        raise ValueError("unsupported route action")
    request_id = uuid.uuid4().hex
    args = ["am", "start", "-n", ACTIVITY, "--es", "route_action", action,
            "--es", "route_request_id", request_id]
    if action in {"load", "delete"}:
        args += ["--es", "route_id", _route_id(route_id)]
    else:
        path = Path(import_file).expanduser()
        if path.stat().st_size > MAX_ROUTE_BYTES:
            raise ValueError("route file is too large")
        raw = json.loads(path.read_text(encoding="utf-8-sig"))
        if not isinstance(raw, dict):
            raise ValueError("route object required")
        raw["_import_request_id"] = request_id
        # Full semantic validation occurs in the same phone RouteStore used by
        # the UI, before any existing route can be replaced.
        encoded = json.dumps(raw, ensure_ascii=False, allow_nan=False, separators=(",", ":"))
        if len(encoded.encode("utf-8")) > MAX_ROUTE_BYTES:
            raise ValueError("route file is too large")
        script = ("umask 077; mkdir -p files && cat > files/route_import.json.tmp && "
                  "chmod 600 files/route_import.json.tmp && mv files/route_import.json.tmp files/route_import.json")
        result = _shell(serial, ["run-as", PACKAGE, "sh", "-c", script], input_text=encoded)
        if result.returncode:
            raise NavigationError("unavailable")
        args += ["--es", "route_import_name", _text(name, 256)]
    result = _shell(serial, args)
    if result.returncode or "Error:" in result.stdout or "Exception" in result.stderr:
        raise NavigationError("unavailable")
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        receipt = _private_json(serial, "route_action_result.json", missing={}, limit=16384)
        if isinstance(receipt, dict) and receipt.get("request_id") == request_id and receipt.get("action") == action:
            if type(receipt.get("ok")) is not bool:
                raise ValueError("invalid route action receipt")
            clean = {"status": "ok" if receipt["ok"] else "route_action_failed", "action": action,
                     "ok": receipt["ok"], "request_id": request_id}
            if receipt.get("route_id"):
                clean["route_id"] = _route_id(receipt["route_id"])
            if not receipt["ok"]:
                clean["message"] = "Phone rejected the route action; check route format and saved route ID"
            return clean
        time.sleep(0.15)
    return {"status": "route_action_timeout", "action": action, "ok": False,
            "request_id": request_id, "message": "Phone did not confirm the action; read route history before retrying"}


def control_navigation(serial: str, action: str, *, longitude=None, latitude=None,
                       name="", session_id="", waypoints=None) -> dict:
    if action not in {"open", "start", "stop", "check_api"}:
        raise ValueError("action must be open, start, stop or check_api")
    args = ["am", "start", "-n", ACTIVITY, "--es", "navigation_action", action]
    if action == "start":
        if longitude is None or latitude is None:
            raise ValueError("start requires destination longitude and latitude in GCJ02")
        lon = _number(longitude, minimum=-180, maximum=180)
        lat = _number(latitude, minimum=-90, maximum=90)
        args += ["--es", "destination_longitude", str(lon), "--es", "destination_latitude", str(lat),
                 "--es", "destination_name", _text(name, 256)]
        if waypoints is not None:
            args += ["--es", "waypoints_json", json.dumps(_waypoints(waypoints), separators=(",", ":"))]
    if session_id:
        args += ["--es", "session_id", _text(session_id, 128)]
    result = _shell(serial, args)
    if result.returncode or "Error:" in result.stdout or "Exception" in result.stderr:
        raise NavigationError("unavailable")
    return {"status": "requested", "action": action, "message": "Phone navigation action requested"}


def _target_adb(serial, arguments, deadline):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise NavigationError("unavailable")
    return _run(["adb", "-s", serial, "shell", shlex.join(arguments)], timeout=min(1.0, remaining))


def _target_find_serial(requested, deadline):
    if requested is not None:
        if not isinstance(requested, str) or not requested or len(requested) > 200 or any(ord(ch) < 32 for ch in requested):
            raise ValueError("invalid device serial")
        return requested
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise NavigationError("disconnected")
    result = _run(["adb", "devices"], timeout=min(1.0, remaining))
    devices = [line.split()[0] for line in result.stdout.splitlines()
               if len(line.split()) >= 2 and line.split()[1] == "device" and not line.startswith("emulator-")]
    if result.returncode or len(devices) != 1:
        raise NavigationError("disconnected")
    return devices[0]


def _target_receipt(serial, request_id, deadline):
    result = _target_adb(serial, ["run-as", PACKAGE, "cat", "files/navigation_target_results/" + target_module.safe_id(request_id) + ".json"], deadline)
    if result.returncode:
        return ("missing" if "No such file" in result.stderr or "No such file" in result.stdout else "unavailable"), None
    try:
        if len(result.stdout.encode("utf-8")) > target_module.MAX_RECEIPT_BYTES:
            raise ValueError("receipt exceeds size limit")
        return "present", target_module.validate_receipt(json.loads(result.stdout), request_id)
    except (ValueError, TypeError, OverflowError, RecursionError):
        return "invalid", None


def _target_current(serial, deadline):
    result = _target_adb(serial, ["run-as", PACKAGE, "cat", "files/navigation.json"], deadline)
    if result.returncode or len(result.stdout.encode("utf-8")) > 256 * 1024:
        raise ValueError("target readback unavailable")
    raw = json.loads(result.stdout)
    started = time.monotonic()
    uptime = _target_adb(serial, ["cat", "/proc/uptime"], deadline)
    if uptime.returncode:
        raise ValueError("target clock unavailable")
    phone_now = float(uptime.stdout.split()[0]) + time.monotonic() - started
    return target_module.current_target(raw, phone_now)


def _target_result(request, receipt=None, current=None, *, conflict=False, reason="ack_timeout", replayed=False):
    matched = bool(receipt is not None and target_module.receipt_matches(request, receipt)
                   and target_module.current_target_matches(request, receipt, current))
    result = {"schema_version": 1, "request_id": request["request_id"], "action": request["action"],
              "coordinate_system": "gcj02", "destination": request["destination"], "waypoints": request["waypoints"],
              "start_requested": request["start_navigation"], "ok": False, "accepted": None, "confirmed": False,
              "current_target_matches": matched, "receipt_received": receipt is not None,
              "outcome": "unknown", "status": "unknown", "reason": reason, "replayed": replayed,
              "navigation_state": current["navigation_state"] if current else receipt["navigation_state"] if receipt else "unknown",
              "current_target": current, "receipt": receipt, "automatic_retry": False}
    if conflict or receipt is not None and receipt["status"] == "request_conflict":
        result.update(accepted=False, outcome="request_conflict", status="request_conflict", reason="request_id_reused")
    elif receipt is not None and receipt["status"] == "rejected":
        result.update(accepted=False, outcome="rejected", status="rejected", reason=receipt["reason"] or "phone_rejected")
    elif receipt is not None and receipt["status"] == "accepted":
        result["accepted"] = True
        if matched:
            result.update(ok=True, confirmed=True, outcome="accepted", status="accepted", reason=None)
        else:
            result["reason"] = "current_target_mismatch" if current is not None else "readback_unavailable"
    elif receipt is not None and receipt["status"] == "unknown" and receipt["reason"]:
        result["reason"] = receipt["reason"]
    return result


def _submit_navigation_target(serial, request):
    # One deadline includes discovery, receipt preflight, the single Intent,
    # acknowledgement and readback. No transport failure triggers resending.
    deadline = time.monotonic() + 14.5
    receipt, current, conflict, replayed = None, None, False, False
    reason = "ack_timeout"
    try:
        serial = _target_find_serial(serial, deadline)
        kind, receipt = _target_receipt(serial, request["request_id"], deadline)
        if receipt is not None:
            replayed = True
            conflict = not target_module.receipt_matches(request, receipt)
        elif kind == "missing":
            arguments = ["am", "start", "-n", ACTIVITY, "--es", "navigation_action", "target_command",
                         "--es", "target_command_json", json.dumps(request, ensure_ascii=False, allow_nan=False, separators=(",", ":"))]
            try:
                delivered = _target_adb(serial, arguments, deadline)
                if delivered.returncode or "Error:" in delivered.stdout or "Exception" in delivered.stderr:
                    reason = "delivery_unknown"
            except NavigationError:
                # The Intent may already have arrived. Only inspect its receipt.
                reason = "delivery_unknown"
        else:
            reason = "invalid_receipt" if kind == "invalid" else "receipt_unavailable"
        ack_deadline = min(deadline, time.monotonic() + 8.0)
        while not conflict and (receipt is None or receipt["status"] == "unknown") and kind not in {"invalid", "unavailable"}:
            if time.monotonic() >= ack_deadline:
                break
            try:
                kind, found = _target_receipt(serial, request["request_id"], ack_deadline)
                if found is not None:
                    receipt = found
                    conflict = not target_module.receipt_matches(request, receipt)
                    if conflict or receipt["status"] != "unknown":
                        break
            except NavigationError:
                kind = "missing"  # Keep observing; never repeat the Intent.
            remaining = ack_deadline - time.monotonic()
            if remaining > 0:
                time.sleep(min(.1, remaining))
        readback_deadline = min(deadline, time.monotonic() + 5.0)
        while time.monotonic() < readback_deadline:
            try:
                current = _target_current(serial, readback_deadline)
                if receipt is None or conflict or receipt["status"] != "accepted" or target_module.current_target_matches(request, receipt, current):
                    break
            except (NavigationError, ValueError, TypeError, IndexError, OverflowError, RecursionError):
                pass
            remaining = readback_deadline - time.monotonic()
            if remaining > 0:
                time.sleep(min(.1, remaining))
    except NavigationError:
        reason = "transport_unavailable"
    return _target_result(request, receipt, current, conflict=conflict, reason=reason, replayed=replayed)


def set_navigation_target(serial, destination, waypoints=None, coordinate_system="gcj02", start_navigation=False, request_id=None):
    raw = {"schema_version": 1, "action": "set", "coordinate_system": coordinate_system,
           "destination": destination, "waypoints": [] if waypoints is None else waypoints,
           "start_navigation": start_navigation}
    if request_id is not None:
        raw["request_id"] = request_id
    request = target_module.normalize_request(raw)
    return _submit_navigation_target(serial, request)


def clear_navigation_target(serial, request_id=None):
    raw = {"schema_version": 1, "action": "clear", "coordinate_system": "gcj02",
           "destination": None, "waypoints": [], "start_navigation": False}
    if request_id is not None:
        raw["request_id"] = request_id
    return _submit_navigation_target(serial, target_module.normalize_request(raw))


def control_navigation_view(serial, request):
    """Apply one display command, then await a fresh matching screenshot. Never retry the Intent."""
    request = viewport_module.normalize_request(request)
    view = "screen" if request["source"] == "route_screen" else "map"
    deadline = time.monotonic() + 18.0
    applied = False
    viewport = None
    def failure(status, outcome="unknown"):
        return {**_map_failure(status, view=view), "request_id": request["request_id"],
                "view_applied": applied, "outcome": outcome, "map_viewport": viewport}
    try:
        serial = _target_find_serial(serial, deadline)
        command = ["am", "start", "-n", ACTIVITY, "--es", "navigation_action", "view_command", "--es",
                   "viewport_json", json.dumps(request, ensure_ascii=False, allow_nan=False, separators=(",", ":"))]
        _target_adb(serial, command, deadline)
        while time.monotonic() < deadline:
            current = _target_adb(serial, ["run-as", PACKAGE, "cat", "files/navigation.json"], deadline)
            if current.returncode == 0 and len(current.stdout.encode("utf-8")) <= 1_000_000:
                raw = json.loads(current.stdout)
                if not isinstance(raw, dict):
                    raise ValueError("invalid viewport state")
                viewport = viewport_module.sanitize(raw.get("map_viewport"))
                if viewport is not None and viewport["request_id"] == request["request_id"]:
                    if not viewport_module.matches(request, viewport):
                        return failure("view_request_conflict", "rejected")
                    if viewport["status"] == "error":
                        outcome = "rejected" if viewport["error"] in {
                            "location_unavailable", "invalid_request", "api_key_missing", "sdk_unavailable"} else "unknown"
                        return failure(viewport["error"], outcome)
                    if viewport["status"] == "applied":
                        applied = True
                        image = _read_navigation_image(serial, max_age_seconds=5, view=view)
                        if image.get("ok") and viewport_module.matches(request, image.get("map_viewport")):
                            return {**image, "request_id": request["request_id"], "view_applied": True, "outcome": "applied"}
            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(min(.3, remaining))
        return failure("view_image_timeout" if applied else "view_outcome_unknown")
    except (NavigationError, ValueError, TypeError, OverflowError):
        return failure("view_transport_unknown")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial")
    parser.add_argument("--action", choices=("read", "open", "start", "stop", "check_api"), default="read")
    parser.add_argument("--web-key-file", "--key-file", dest="web_key_file",
                        help="Private JSON file with web_api_key and security_js_code; never pass secrets as arguments")
    parser.add_argument("--longitude", type=float, help="Destination longitude in GCJ02")
    parser.add_argument("--latitude", type=float, help="Destination latitude in GCJ02")
    parser.add_argument("--name", default="")
    parser.add_argument("--session-id", default="")
    parser.add_argument("--waypoints", help="GCJ02 intermediate points as JSON [[longitude,latitude],...], maximum eight")
    targets = parser.add_mutually_exclusive_group()
    targets.add_argument("--set-target", metavar="JSON_FILE", help="Submit an acknowledged GCJ02 destination/ordered waypoints; defaults to idle")
    targets.add_argument("--clear-target", action="store_true", help="Explicitly clear phone target; does not disable coarse context")
    targets.add_argument("--target-request-stdin", action="store_true", help="Read one complete set-only target request JSON from stdin")
    parser.add_argument("--start-navigation", action="store_true", help="Request phone walking navigation with --set-target")
    parser.add_argument("--request-id", help="Safe target request ID; reuse only for the identical request")
    history = parser.add_mutually_exclusive_group()
    history.add_argument("--list-routes", action="store_true", help="Read phone route history without launching the app")
    history.add_argument("--load-route", metavar="ID", help="Load a saved route for preview; does not start navigation")
    history.add_argument("--delete-route", metavar="ID")
    history.add_argument("--import-route", metavar="FILE", help="Import a saved phone/Argus walking route JSON")
    history.add_argument("--export-route", metavar="ID")
    parser.add_argument("--output", metavar="FILE", help="Write an exported route JSON to a local file")
    parser.add_argument("--watch", type=float, metavar="SECONDS", help="Read-only polling interval")
    parser.add_argument("--coarse-read", action="store_true", help="Read only independent coarse geographic context")
    pictures = parser.add_mutually_exclusive_group()
    pictures.add_argument("--map", action="store_true", help="Read the existing navigation road-map PNG and metadata; never launch the app")
    pictures.add_argument("--screen", action="store_true", help="Read the existing navigation-panel PNG including directions/distances; excludes settings and system bars")
    pictures.add_argument("--view-request-stdin", action="store_true", help="Apply display zoom/offset JSON from stdin and return the matching screenshot; no navigation/motion")
    parser.add_argument("--coarse-enabled", choices=("on", "off"), help="Explicitly configure the phone coarse-location module")
    parser.add_argument("--coarse-provider", help="Registered phone provider ID, initially system")
    parser.add_argument("--max-snapshot-age", type=float, default=5.0)
    parser.add_argument("--max-location-age", type=float, default=5.0)
    parser.add_argument("--max-accuracy", type=float, default=50.0)
    args = parser.parse_args(argv)
    coarse_control = args.coarse_enabled is not None or args.coarse_provider is not None
    has_history = bool(args.list_routes or args.load_route or args.delete_route or args.import_route or args.export_route)
    has_target = bool(args.set_target or args.clear_target or args.target_request_stdin)
    if (args.map or args.screen or args.view_request_stdin) and (has_target or has_history or args.action != "read" or args.web_key_file or args.watch is not None
                     or coarse_control or args.coarse_read or args.longitude is not None or args.latitude is not None
                     or args.name or args.session_id or args.waypoints is not None or args.output):
        parser.error("--map/--screen are single read-only observations and cannot be combined with other actions")
    if has_target and (has_history or args.action != "read" or args.web_key_file or args.watch is not None or coarse_control
                       or args.coarse_read or args.longitude is not None or args.latitude is not None or args.name
                       or args.session_id or args.waypoints is not None or args.output):
        parser.error("target commands cannot be combined with other actions or observation flags")
    if args.start_navigation and not args.set_target or args.request_id and not (args.set_target or args.clear_target):
        parser.error("--start-navigation/--request-id require the corresponding target command")
    if has_history and (args.action != "read" or args.watch is not None or args.web_key_file):
        parser.error("route history actions cannot be combined with navigation/key/watch actions")
    if (has_history and (coarse_control or args.coarse_read)) or coarse_control and (args.action != "read" or args.web_key_file):
        parser.error("coarse controls cannot be combined with route history, navigation or key actions")
    if args.output and not args.export_route:
        parser.error("--output requires --export-route")
    if args.waypoints is not None and args.action != "start":
        parser.error("--waypoints requires --action start")
    values = (args.max_snapshot_age, args.max_location_age, args.max_accuracy)
    if any(not math.isfinite(value) or value <= 0 for value in values):
        parser.error("age and accuracy limits must be finite and positive")
    if args.watch is not None and (not math.isfinite(args.watch) or args.watch < 0.2):
        parser.error("--watch must be finite and at least 0.2 seconds")
    def emit(value):
        print(json.dumps(value, ensure_ascii=False, allow_nan=False), flush=True)
    try:
        if args.view_request_stdin:
            try:
                body = sys.stdin.buffer.read(4097)
                if len(body) > 4096:
                    raise ValueError("viewport command too large")
                request = viewport_module.normalize_request(json.loads(body.decode("utf-8")))
            except (ValueError, TypeError, OverflowError):
                emit({"ok": False, "status": "invalid_view_request", "view_applied": False, "outcome": "not_sent"})
                return 1
            result = control_navigation_view(args.serial, request)
            emit(result)
            return 0 if result["ok"] else 1
        if args.map or args.screen:
            read_image = read_navigation_screen if args.screen else read_navigation_map
            result = read_image(args.serial, max_age_seconds=args.max_snapshot_age)
            emit(result)
            return 0 if result["ok"] else 1
        if has_target:
            try:
                if args.target_request_stdin:
                    body = sys.stdin.buffer.read(target_module.MAX_REQUEST_BYTES + 1)
                    if len(body) > target_module.MAX_REQUEST_BYTES:
                        raise ValueError("target request exceeds size limit")
                    request = target_module.normalize_request(json.loads(body.decode("utf-8")), allow_clear=False, require_standard=True)
                elif args.clear_target:
                    raw = {"schema_version": 1, "action": "clear", "coordinate_system": "gcj02",
                           "destination": None, "waypoints": [], "start_navigation": False}
                    if args.request_id:
                        raw["request_id"] = args.request_id
                    request = target_module.normalize_request(raw)
                else:
                    file = Path(args.set_target).expanduser()
                    if file.stat().st_size > target_module.MAX_REQUEST_BYTES:
                        raise ValueError("target request exceeds size limit")
                    raw = json.loads(file.read_text(encoding="utf-8-sig"))
                    if not isinstance(raw, dict):
                        raise ValueError("target request must be an object")
                    if args.request_id:
                        raw["request_id"] = args.request_id
                    if args.start_navigation:
                        raw["start_navigation"] = True
                    request = target_module.normalize_request(raw, allow_clear=False)
            except (ValueError, TypeError, OverflowError, OSError, RecursionError):
                emit({"ok": False, "accepted": False, "confirmed": False, "current_target_matches": False,
                      "receipt_received": False, "outcome": "rejected", "status": "invalid_request", "reason": "invalid_request"})
                return 1
            emit(_submit_navigation_target(args.serial, request))
            return 0
        if coarse_control:
            emit(configure_coarse_location(find_serial(args.serial),
                                          enabled=None if args.coarse_enabled is None else args.coarse_enabled == "on",
                                          provider=args.coarse_provider))
            if args.watch is None:
                return 0
        if has_history:
            serial = find_serial(args.serial)
            if args.list_routes:
                emit(list_routes(serial))
            elif args.export_route:
                route = export_route(serial, args.export_route)
                if args.output:
                    output = Path(args.output).expanduser()
                    output.write_text(json.dumps(route, ensure_ascii=False, allow_nan=False, indent=2) + "\n", encoding="utf-8")
                    emit({"status": "exported", "route_id": args.export_route, "output": str(output.resolve())})
                else:
                    emit(route)
            else:
                action = "load" if args.load_route else "delete" if args.delete_route else "import"
                result = route_action(serial, action, route_id=args.load_route or args.delete_route,
                                      import_file=args.import_route, name=args.name)
                emit(result)
                return 0 if result["ok"] else 1
            return 0
        if args.web_key_file or args.action != "read":
            serial = find_serial(args.serial)
            if args.web_key_file:
                emit(configure_web_key(serial, args.web_key_file))
            if args.action != "read":
                emit(control_navigation(serial, args.action, longitude=args.longitude, latitude=args.latitude,
                                        name=args.name, session_id=args.session_id, waypoints=args.waypoints))
            if args.watch is None:
                return 0
        while True:
            result = read_navigation(args.serial, max_snapshot_age_seconds=args.max_snapshot_age,
                                     max_location_age_seconds=args.max_location_age, max_accuracy_m=args.max_accuracy)
            emit(result.get("coarse_location", coarse_module.failure_snapshot("unavailable")) if args.coarse_read else result)
            if args.watch is None:
                return 0
            time.sleep(args.watch)
    except NavigationError as error:
        emit(failure_snapshot(error.status))
        return 1
    except (ValueError, OSError, TypeError):
        emit(failure_snapshot("invalid"))
        return 1
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
