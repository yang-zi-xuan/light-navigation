"""Independent coarse geographic context. Never produces navigation or body turns."""
from __future__ import annotations

import math
import re
import time


STATES = {"ready", "disabled", "waiting_location", "poor_accuracy", "stale_location",
          "permission_denied", "provider_unavailable", "unsupported_provider", "error"}
PROVIDERS = {"system": frozenset({"gps", "network"})}
MAX_AGE_SECONDS = 30.0
MAX_ACCURACY_M = 200.0
MIN_BEARING_RATIO = 3.0
PROVIDER_ID_PATTERN = r"[a-z][a-z0-9_]{0,39}"


def register_provider(provider_id, location_providers):
    """Register trusted source labels in code; never import a module named by telemetry."""
    if not isinstance(provider_id, str) or not re.fullmatch(PROVIDER_ID_PATTERN, provider_id) or provider_id == "ip" or provider_id in PROVIDERS:
        raise ValueError("invalid provider ID")
    labels = frozenset(location_providers)
    if not labels or any(not isinstance(label, str) or not re.fullmatch(PROVIDER_ID_PATTERN, label) or label == "ip" for label in labels):
        raise ValueError("invalid location providers")
    PROVIDERS[provider_id] = labels


def _number(value, low=0.0, high=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("numeric field required")
    value = float(value)
    if not math.isfinite(value) or value < low or high is not None and value > high:
        raise ValueError("numeric field out of range")
    return value


def _integer(value):
    if type(value) is not int or value < 0:
        raise ValueError("nonnegative integer required")
    return value


def _text(value, maximum=256):
    if not isinstance(value, str):
        raise ValueError("text required")
    value = "".join(ch for ch in value[:maximum] if ch >= " " and ch != "\x7f")
    value = re.sub(r"https?://\S+", "[redacted URL]", value, flags=re.I)
    value = re.sub(r"(?i)(?:api[_ -]?key|web_service_api_key|token|secret)\s*[:=]\s*\S+", "[redacted credential]", value)
    return re.sub(r"(?<![A-Za-z0-9])[a-fA-F0-9]{32}(?![A-Za-z0-9])", "[redacted token]", value)


def _position(value, system):
    if not isinstance(value, dict) or value.get("coordinate_system") != system:
        raise ValueError("coordinate system mismatch")
    return {"longitude": _number(value.get("longitude"), -180, 180),
            "latitude": _number(value.get("latitude"), -90, 90), "coordinate_system": system}


def failure_snapshot(status="unavailable", enabled=True, provider_id="system"):
    return {"schema_version": 1, "source": "phone_coarse_location", "enabled": enabled,
            "provider_id": provider_id if provider_id in PROVIDERS else "unknown",
            "state": status if status in STATES else "error", "status": status,
            "ok": False, "fresh": False, "reference_only": True, "navigable": False,
            "usable_for_visual_context": False, "navigation": None,
            "location": None, "map_location": None, "target": None, "target_reference": None,
            "snapshot_age_seconds": None, "effective_location_age_seconds": None,
            "effective_map_location_age_seconds": None,
            "limits": {"max_location_age_ms": 30000, "max_accuracy_m": 200,
                       "bearing_min_distance_accuracy_ratio": 3},
            "direction_frame": "geographic_north_not_robot_left_right"}


def _reference(location, target, accuracy, ratio):
    a, b = math.radians(location["latitude"]), math.radians(target["latitude"])
    delta = math.radians(target["longitude"] - location["longitude"])
    hav = math.sin((b - a) / 2) ** 2 + math.cos(a) * math.cos(b) * math.sin(delta / 2) ** 2
    distance = 12742000 * math.asin(math.sqrt(max(0.0, min(1.0, hav))))
    reliable = distance >= accuracy * ratio
    bearing = ((math.degrees(math.atan2(math.sin(delta) * math.cos(b),
                                       math.cos(a) * math.sin(b) - math.sin(a) * math.cos(b) * math.cos(delta))) + 360) % 360
               if reliable else None)
    direction = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")[int((bearing + 22.5) // 45) % 8] if reliable else None
    return {"distance_m": distance, "geographic_bearing_deg": bearing,
            "geographic_direction": direction, "bearing_reliable": reliable,
            "reason": "ready" if reliable else "target_too_close_for_accuracy"}


def sanitize_snapshot(raw, android_uptime_seconds=None, *, elapsed_seconds=0.0, enabled=None, _add_host_delay=True):
    """Whitelist/recompute quality; phone uptime is required for raw Android data.

    Already transported snapshots carry only their accumulated snapshot age.
    Position age and target direction are recalculated at every receiver. The
    producer's ready/usable flags and target_reference are never trusted.
    """
    if enabled is False:
        return failure_snapshot("disabled", False)
    try:
        elapsed = _number(elapsed_seconds)
        if not isinstance(raw, dict) or type(raw.get("schema_version")) is not int or raw["schema_version"] != 1:
            raise ValueError("schema mismatch")
        if raw.get("source") != "phone_coarse_location" or raw.get("state") not in STATES:
            raise ValueError("source mismatch")
        if type(raw.get("enabled")) is not bool:
            raise ValueError("enabled flag required")
        if not raw["enabled"] or raw["state"] == "disabled":
            return failure_snapshot("disabled", False)
        provider_id = raw.get("provider_id")
        if not isinstance(provider_id, str) or not re.fullmatch(PROVIDER_ID_PATTERN, provider_id):
            raise ValueError("provider ID required")
        result = failure_snapshot("waiting_location", raw["enabled"], provider_id)
        result["provider_id"] = provider_id if provider_id in PROVIDERS else "unknown"
        result.update(seq=_integer(raw.get("seq")), updated_at_unix_ms=_integer(raw.get("updated_at_unix_ms")),
                      updated_elapsed_realtime_ms=_integer(raw.get("updated_elapsed_realtime_ms")))
        updated = result["updated_elapsed_realtime_ms"]
        if android_uptime_seconds is not None:
            snapshot_age = (_number(android_uptime_seconds) * 1000 - updated) / 1000
            if snapshot_age < -0.002:
                raise ValueError("future or different-boot snapshot")
            snapshot_age = max(0.0, snapshot_age) + elapsed
        else:
            snapshot_age = _number(raw.get("snapshot_age_seconds")) + elapsed
            if _add_host_delay and "host_age_reference_monotonic_ns" in raw:
                reference = _integer(raw["host_age_reference_monotonic_ns"])
                host_delay = (time.monotonic_ns() - reference) / 1e9
                if host_delay < -0.002:
                    raise ValueError("host age reference from the future")
                snapshot_age += max(0.0, host_delay)
        result["snapshot_age_seconds"] = snapshot_age
        result["host_age_reference_monotonic_ns"] = time.monotonic_ns()
        if not raw["enabled"] or raw["state"] == "disabled":
            result.update(state="disabled", status="disabled", enabled=False)
            return result
        if provider_id not in PROVIDERS:
            result.update(state="unsupported_provider", status="unsupported_provider")
            return result
        limits = raw.get("limits")
        if not isinstance(limits, dict):
            raise ValueError("limits required")
        max_age = min(MAX_AGE_SECONDS, _number(limits.get("max_location_age_ms"), 1) / 1000)
        max_accuracy = min(MAX_ACCURACY_M, _number(limits.get("max_accuracy_m"), 0.001))
        ratio = max(MIN_BEARING_RATIO, _number(limits.get("bearing_min_distance_accuracy_ratio"), 0.001))
        result["limits"] = {"max_location_age_ms": max_age * 1000, "max_accuracy_m": max_accuracy,
                            "bearing_min_distance_accuracy_ratio": ratio}
        if raw["state"] in {"permission_denied", "provider_unavailable", "unsupported_provider", "error"}:
            result.update(state=raw["state"], status=raw["state"])
            return result
        location = raw.get("location")
        if location is None:
            if raw["state"] in {"waiting_location", "poor_accuracy", "stale_location"}:
                result.update(state=raw["state"], status=raw["state"])
            return result
        position = _position(location, "wgs84")
        if location.get("provider") not in PROVIDERS[provider_id]:
            result.update(state="provider_unavailable", status="wrong_location_provider")
            return result
        if type(location.get("is_mock")) is not bool:
            raise ValueError("mock flag required")
        if location["is_mock"]:
            result.update(state="error", status="mock_location")
            return result
        accuracy = _number(location.get("accuracy_m"), 0.001)
        source_age = _number(location.get("age_ms"))
        fix = _number(location.get("fix_elapsed_realtime_ms"))
        if abs(updated - source_age - fix) > 2:
            raise ValueError("raw fix clock mismatch")
        result["effective_location_age_seconds"] = source_age / 1000 + snapshot_age
        if snapshot_age > max_age or result["effective_location_age_seconds"] > max_age:
            result.update(state="stale_location", status="stale_location")
            return result
        if accuracy > max_accuracy:
            result.update(state="poor_accuracy", status="poor_accuracy")
            return result
        position.update(provider=location["provider"], accuracy_m=accuracy, age_ms=source_age,
                        is_mock=False, fix_elapsed_realtime_ms=fix)
        result.update(state="ready", status="ready", ok=True, fresh=True,
                      usable_for_visual_context=True, location=position)
        target = raw.get("target")
        if target is not None:
            try:
                result["target"] = _position(target, "gcj02")
                result["target"]["name"] = _text(target.get("name", ""))
            except (ValueError, TypeError, OverflowError):
                result["target_status"] = "invalid_target"
        mapped = raw.get("map_location")
        result["map_status"] = "waiting_conversion"
        if mapped is not None:
            try:
                converted = _position(mapped, "gcj02")
                map_age = _number(mapped.get("age_ms"))
                source_fix = _number(mapped.get("source_fix_elapsed_realtime_ms"))
                if abs(source_fix - fix) > 2 or abs(updated - map_age - source_fix) > 2 or abs(source_age - map_age) > 2:
                    raise ValueError("conversion belongs to a different fix")
                effective_map_age = map_age / 1000 + snapshot_age
                if effective_map_age > max_age:
                    raise ValueError("conversion is stale")
                converted.update(age_ms=map_age, source_fix_elapsed_realtime_ms=source_fix)
                result.update(map_location=converted, effective_map_location_age_seconds=effective_map_age, map_status="ready")
                if result["target"] is not None:
                    result["target_reference"] = _reference(converted, result["target"], accuracy, ratio)
            except (ValueError, TypeError, OverflowError):
                result.update(status="bad_conversion", map_status="bad_conversion", map_location=None, target_reference=None)
        elif raw.get("map_status") == "bad_conversion":
            result.update(status="bad_conversion", map_status="bad_conversion")
        return result
    except (ValueError, TypeError, KeyError, OverflowError):
        return failure_snapshot("invalid")


def age_snapshot(snapshot, elapsed_seconds):
    if isinstance(snapshot, dict) and snapshot.get("snapshot_age_seconds") is None:
        status = snapshot.get("status")
        allowed = STATES | {"unavailable", "invalid", "mock_location", "wrong_location_provider"}
        return failure_snapshot(status if isinstance(status, str) and status in allowed else "invalid", snapshot.get("enabled") is not False)
    try:
        elapsed = _number(elapsed_seconds)
        if isinstance(snapshot, dict) and "host_age_reference_monotonic_ns" in snapshot:
            reference = _integer(snapshot["host_age_reference_monotonic_ns"])
            actual_elapsed = (time.monotonic_ns() - reference) / 1e9
            if actual_elapsed < -0.002:
                raise ValueError("future host age reference")
            # A caller's cache age and this host clock describe the same time
            # interval. Take the larger value rather than adding it twice.
            elapsed = max(elapsed, actual_elapsed)
        return sanitize_snapshot(snapshot, elapsed_seconds=elapsed, _add_host_delay=False)
    except (ValueError, TypeError, OverflowError):
        return failure_snapshot("invalid")


def observation_from_navigation(frame, *, elapsed_seconds=None, enabled=True):
    """Decode the nested channel even when strict navigation has ok=false."""
    if not enabled:
        return failure_snapshot("disabled", False)
    raw = frame.get("coarse_location") if isinstance(frame, dict) else None
    result = failure_snapshot("unavailable") if raw is None else age_snapshot(raw, 0 if elapsed_seconds is None else elapsed_seconds)
    result.update(sensor="phone_coarse_location", available=raw is not None)
    return result
