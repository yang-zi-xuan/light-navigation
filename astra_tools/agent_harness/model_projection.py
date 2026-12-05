"""Prepare native MCP results while honoring the observation GPS setting."""

import copy
import os


# Phone GPS / geographic coordinates reach the model as long-distance context; the
# manual states they drift and are not a basis for motion. Set
# LONGAN_MODEL_GEOLOCATION=0 to withhold them again. Archives always keep them.
_GEO_KEYS = frozenset({"location", "map_location", "coarse_location", "next_waypoint", "destination",
                       "target_waypoints", "origin", "center", "bounds", "anchor_source",
                       "effective_location_age_seconds", "effective_map_location_age_seconds"})


def _geolocation_exposed():
    return os.getenv("LONGAN_MODEL_GEOLOCATION", "1").strip().lower() not in {"0", "false", "no", "off"}


def _is_coordinate(value):
    if isinstance(value, dict):
        return bool({"longitude", "latitude", "lng", "lat"} & set(value)) or {"west", "east", "south", "north"} <= set(value)
    if isinstance(value, list):
        return bool(value) and all(_is_coordinate(item) for item in value)
    return False


def strip_geolocation(value):
    """Remove geographic positions anywhere in a tool result; keep everything else."""
    if isinstance(value, list):
        return [strip_geolocation(item) for item in value]
    if not isinstance(value, dict):
        return value
    result = {}
    for key, item in value.items():
        if key in _GEO_KEYS or _is_coordinate(item):
            continue
        result[key] = strip_geolocation(item)
    return result


def compact_codex_result(tool, data):
    """Copy the native MCP result, honoring the observation GPS setting."""
    result = copy.deepcopy(data)
    if tool == "navigation_observe" and not _geolocation_exposed():
        return strip_geolocation(result)
    return result
