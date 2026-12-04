"""Compact known observation receipts for model input, never their archives.

Only outputs paired with an actual known tool call are projected. Unknown
business fields and non-text/image blocks remain intact. There is no token
limit, truncation, tool execution, or change to action arguments here.
"""
from __future__ import annotations

import copy
import json
import math


_LIDAR_TOOLS = {"observe_lidar", "set_lidar_goal", "query_lidar_goal", "cancel_lidar_goal"}
_POCKET_TOOLS = {"observe_pocket3_at", "observe_pocket3_state", "set_pocket3_control"}
_INTERNAL = {"owner_id", "map_session_id", "control_epoch", "generation", "goal_id",
             "snapshot_id", "replaces_goal_id", "accepted_monotonic", "updated_monotonic"}
_GRID_DEBUG = {"source_grid_width", "source_grid_height", "source_grid_resolution",
               "source_grid_origin_x", "source_grid_origin_y", "source_grid_bounds", "source_bounds"}
_BRIEF_STATE_KEYS = {"ok", "available", "connected", "valid", "fresh", "stamp_ns", "receive_time_ns",
                     "timestamp_source", "timestamp_valid", "age_ms", "source_age_ms", "error", "position"}
_CONTROL_KEYS = {"control", "requested_value", "request_id", "ok", "success", "outcome",
                 "may_have_applied", "applied_value", "current_value", "feedback_valid",
                 "physical_arrival_confirmed", "issued_at_unix_ns", "message", "error"}
_AXIS_KEYS = {"target_deg", "reported_deg", "error_deg", "tolerance_deg", "state_stamp_ns",
              "receive_time_ns", "confirmed_at_unix_ns", "confirmation"}
_POSITION_KEYS = {"pan_deg", "tilt_deg", "roll_deg", "zoom_ratio", "zoom_raw", "angle_reference"}


def _without(value, names):
    return {key: child for key, child in value.items() if key not in names}


def _goal(value):
    return _without(value, _INTERNAL) if isinstance(value, dict) else value


def _successful(value):
    return (value.get("ok") is True and value.get("fresh") is not False
            and not value.get("error") and value.get("outcome") != "unknown"
            and not value.get("command_outcome_unknown") and not value.get("outcome_unknown"))


def _omit_empty(result, keys):
    for key in keys:
        if key in result and (result[key] is None or result[key] == [] or result[key] == {}):
            result.pop(key)


def _lidar(value, arguments, visible=()):
    if not isinstance(value, dict) or not any(key in value for key in ("ok", "pose", "accepted", "cancelled")):
        return value
    result = _without(value, _INTERNAL | {"trajectory_samples", "bridge_age_s"})
    for key in ("active_goal", "pending_goal", "last_goal"):
        if key in result:
            result[key] = _goal(result[key])
    views = result.get("views")
    selected = value.get("view", arguments.get("view", "fused"))
    if isinstance(views, dict) and isinstance(selected, str) and selected in views:
        # Keep new/unknown view metadata, but omit the other known picture's
        # coordinate table: it did not accompany this observation.
        result["views"] = {key: child for key, child in views.items()
                           if key == selected or key not in {"overview", "local", "grid", "fused"}}
        metadata = result["views"][selected]
        if isinstance(metadata, dict):
            result["views"][selected] = _without(metadata, _GRID_DEBUG)
    if _successful(value):
        # These are bridge diagnostics; ready/health/manual state and source
        # sample times remain explicit. No false/error result is simplified.
        for key in ("remote_fresh", "sdk_status_fresh", "bridge_reason", "rendered_stamp_ns"):
            result.pop(key, None)
        _omit_empty(result, {"active_goal", "pending_goal", "last_goal"})
        if isinstance(result.get("distances"), dict):
            result["distances"] = dict(result["distances"])
            _omit_empty(result["distances"], {"goal_straight_line_m", "active_path_remaining_m"})
        # Only remove a duplicate coordinate table when that exact observation
        # is present in the actual visible-image metadata of this request.
        for image in visible:
            if (image.get("sensor") != "lidar_map" and image.get("source_tool") != "observe_lidar"):
                continue
            stamp = value.get("stamp_ns", value.get("observation_stamp_ns"))
            if (not isinstance(selected, str) or not isinstance(stamp, int) or stamp <= 0 or image.get("stamp_ns") != stamp
                    or not value.get("map_session_id") or image.get("map_session_id") != value["map_session_id"]
                    or image.get("view") != selected):
                continue
            image_views = image.get("views")
            shown = image_views.get(selected) if isinstance(image_views, dict) and isinstance(selected, str) else None
            remaining = (result.get("views") or {}).get(selected)
            if isinstance(shown, dict) and isinstance(remaining, dict):
                remaining = {key: child for key, child in remaining.items() if key not in shown or shown[key] != child}
                if remaining:
                    result["views"][selected] = remaining
                else:
                    result["views"].pop(selected)
                    if not result["views"]:
                        result.pop("views")
            if ("pose" in value and image.get("pose") == value["pose"]
                    and image.get("pose_stamp_ns") == value.get("pose_stamp_ns")):
                result.pop("pose", None)
                result.pop("pose_stamp_ns", None)
            break
    return result


def _frame(value):
    if not isinstance(value, dict):
        return value
    result = _without(value, {"receive_time_ns"})
    for dimension in ("width", "height"):
        duplicate = "jpeg_"+dimension
        if dimension in result and result.get(duplicate) == result[dimension]:
            result.pop(duplicate, None)
    if isinstance(result.get("ok"), bool) and result.get("upstream_ok") is result["ok"]:
        result.pop("upstream_ok", None)
    return result


def _successful_frame(value):
    result = _frame(value)
    if not isinstance(result, dict) or not _successful(result):
        return result
    for key in ("age_ms", "source_age_ms"):
        result.pop(key, None)
    # Standard stream names are already identified by tool name/resolution.
    # Unexpected source names stay visible instead of being called redundant.
    if result.get("sensor") in {"pocket3_image", "pocket3_image_hd"}:
        result.pop("sensor", None)
    if result.get("topic") in {"/sensors/pocket3/image_low_raw", "/sensors/pocket3/image_hd_raw"}:
        result.pop("topic", None)
    return result


def _known_healthy_state(value):
    return (isinstance(value, dict) and not (set(value)-_BRIEF_STATE_KEYS)
            and isinstance(value.get("position"), dict) and not (set(value["position"])-_POSITION_KEYS)
            and all(value.get(key) is True for key in ("ok", "fresh", "connected"))
            and all(value[key] is True for key in ("valid", "available", "timestamp_valid") if key in value)
            and not value.get("error"))


def _ordinary_controls(values):
    return (isinstance(values, list) and all(
        isinstance(value, dict) and not (set(value)-_CONTROL_KEYS)
        and value.get("ok") is True and value.get("success") is True
        and value.get("control") in {"pan_deg", "tilt_deg"}
        and value.get("outcome") == "accepted" and not value.get("error") for value in values))


def _ordinary_axis_confirmation(values):
    return (isinstance(values, dict) and not (set(values)-{"pan_deg", "tilt_deg"}) and all(
        isinstance(value, dict) and not (set(value)-_AXIS_KEYS)
        and value.get("confirmation") == "state_readback" for value in values.values()))


def _pocket(value, arguments, tool):
    if not isinstance(value, dict) or not any(key in value for key in ("ok", "sensor", "reported_position")):
        return value
    result = dict(value)
    # Source timestamps, validity, readback/physical distinction and unknown
    # outcomes are all retained, even when two values appear redundant.
    if tool == "observe_pocket3_at":
        control_results = value.get("control_results")
        control_values = control_results if isinstance(control_results, list) else []
        success = (_successful(value) and value.get("stage") == "complete" and not value.get("failure_stage")
                   and not any(isinstance(child, dict) and (child.get("outcome") == "unknown"
                               or child.get("command_outcome_unknown") or child.get("outcome_unknown"))
                               for child in control_values))
        if not success:
            return result
        if success:
            if _known_healthy_state(value.get("state_before")):
                result.pop("state_before", None)
            after = value.get("state_after")
            if _known_healthy_state(after) and after.get("position") == value.get("reported_position"):
                # Keep the final source sample time once; it is the evidence
                # behind reported_position, not an inferred physical pose.
                result["state_after"] = {key: child for key, child in after.items()
                                         if key in {"stamp_ns", "ok", "fresh"}}
            if _ordinary_controls(value.get("control_results")):
                result.pop("control_results", None)
            if _ordinary_axis_confirmation(value.get("axis_confirmations")):
                result.pop("axis_confirmations", None)
            result.pop("state_confirmed_monotonic_ns", None)
            result.pop("settle_reset_count", None)
            if value.get("target_readback_position") == value.get("applied_position"):
                result.pop("target_readback_position", None)
            if value.get("target_readback_position") == value.get("requested_position"):
                result.pop("target_readback_position", None)
            applied, reported = value.get("applied_position"), value.get("reported_position")
            if (isinstance(applied, dict) and applied and isinstance(reported, dict)
                    and all(key in reported and reported[key] == child for key, child in applied.items())):
                result.pop("applied_position", None)
            tolerances, errors = value.get("angle_tolerance_deg"), value.get("angle_error_deg")
            if (isinstance(tolerances, dict) and isinstance(errors, dict)
                    and set(tolerances) == set(errors) == {"pan_deg", "tilt_deg"}
                    and all(isinstance(tolerances[key], (int, float)) and not isinstance(tolerances[key], bool)
                            and isinstance(errors[key], (int, float)) and not isinstance(errors[key], bool)
                            and math.isfinite(tolerances[key]) and math.isfinite(errors[key])
                            and 0 <= errors[key] <= tolerances[key] for key in errors)):
                result.pop("angle_tolerance_deg", None)
                result.pop("angle_error_deg", None)
            result.pop("finished_at_unix_ns", None)
            _omit_empty(result, {"failure_stage", "waiting_axis", "wait_reason", "pending_streams", "pending_axes",
                                 "control_results", "axis_confirmations", "images", "frames"})
            if (isinstance(value.get("image_stream_order"), list) and isinstance(value.get("images"), dict)
                    and value["image_stream_order"] == list(value["images"])):
                result.pop("image_stream_order", None)
        # Do not lose differing streams, errors or fresh/unknown information.
        if "frames" in value and value.get("frames") == value.get("images"):
            result.pop("frames", None)
        for key in ("frames", "images"):
            if isinstance(result.get(key), dict):
                result[key] = {name: _successful_frame(frame) for name, frame in result[key].items()}
    elif tool == "observe_pocket3_state":
        if not _successful(value):
            return result
        result.pop("receive_time_ns", None)
        # The ROS header is redundant only when its stamp and frame can be
        # represented without dropping a new external header field.
        header = value.get("header")
        if isinstance(header, dict) and set(header) <= {"stamp", "frame_id"}:
            stamp = header.get("stamp")
            if (isinstance(stamp, dict) and set(stamp) <= {"sec", "nanosec"}
                    and isinstance(stamp.get("sec"), int) and isinstance(stamp.get("nanosec"), int)
                    and stamp["sec"]*1_000_000_000+stamp["nanosec"] == value.get("stamp_ns")):
                result.pop("header", None)
                if "frame_id" in header:
                    result.setdefault("frame_id", header["frame_id"])
    # set_pocket3_control may have an unknown result after a timeout. Its
    # receipt stays verbatim; especially do not collapse accepted into done.
    return result


def _business(value, arguments, tool, visible=()):
    if not isinstance(value, dict) or value.get("type") in {
            "image", "input_image", "image_url", "tool_manual", "tool_manual_reference"}:
        return value
    if tool in _LIDAR_TOOLS:
        return _lidar(value, arguments, visible)
    return _pocket(value, arguments, tool)


def _output(value, arguments, tool, visible=()):
    if isinstance(value, str):
        try:
            parsed = json.loads(value)
        except (ValueError, TypeError):
            return value
        projected = _output(parsed, arguments, tool, visible)
        return json.dumps(projected, ensure_ascii=False, separators=(",", ":")) if projected != parsed else value
    if isinstance(value, list):
        # SDK transport blocks can contain raw image data: only text blocks
        # are eligible, never arbitrary nested content inside business JSON.
        return [_output(child, arguments, tool, visible) if isinstance(child, dict) else child for child in value]
    if not isinstance(value, dict):
        return value
    if value.get("type") in {"text", "input_text"} and isinstance(value.get("text"), str):
        result = dict(value)
        result["text"] = _output(value["text"], arguments, tool, visible)
        return result
    if (isinstance(value.get("content"), list)
            and any(key in value for key in ("isError", "structuredContent", "_meta"))):
        result = dict(value)
        result["content"] = _output(value["content"], arguments, tool, visible)
        if isinstance(value.get("structuredContent"), dict):
            result["structuredContent"] = _business(value["structuredContent"], arguments, tool, visible)
        return result
    return _business(value, arguments, tool, visible)


def _visible_image_metadata(items):
    result = []
    for item in items:
        if not isinstance(item, dict) or item.get("role") != "user" or not isinstance(item.get("content"), list):
            continue
        blocks = item["content"]
        for index, block in enumerate(blocks[:-1]):
            if (not isinstance(block, dict) or block.get("type") != "input_text"
                    or not isinstance(block.get("text"), str)
                    or not block["text"].startswith("本次实际输入图片：")
                    or not isinstance(blocks[index+1], dict) or blocks[index+1].get("type") != "input_image"):
                continue
            try:
                value = json.loads(block["text"].split("：", 1)[1])
            except (ValueError, TypeError):
                continue
            if isinstance(value, dict) and isinstance(value.get("metadata"), dict):
                result.append(value["metadata"])
    return result


def compact_tool_outputs(input_items):
    """Return a detached projection; preserve calls and unknown receipts exactly."""
    result = copy.deepcopy(input_items)
    if not isinstance(result, list):
        return result
    visible = _visible_image_metadata(result)
    calls = {}
    for item in result:
        if not isinstance(item, dict) or item.get("type") != "function_call":
            continue
        call_id = item.get("call_id")
        name = item.get("name")
        if not isinstance(call_id, str) or not isinstance(name, str):
            continue
        tool = name.replace(":", ".").replace("/", ".").split(".")[-1]
        arguments = item.get("arguments", {})
        if isinstance(arguments, str):
            try:
                arguments = json.loads(arguments)
            except (ValueError, TypeError):
                arguments = {}
        arguments = arguments if isinstance(arguments, dict) else {}
        previous = calls.get(call_id)
        # Ambiguous/reused call IDs must never select a different compactor.
        calls[call_id] = (tool, arguments) if previous in (None, (tool, arguments)) else (None, {})
    for item in result:
        if not isinstance(item, dict) or item.get("type") != "function_call_output":
            continue
        tool, arguments = calls.get(item.get("call_id"), (None, {}))
        if tool in _LIDAR_TOOLS | _POCKET_TOOLS and "output" in item:
            item["output"] = _output(item["output"], arguments, tool, visible)
    return result


def compact_memory_overview(value):
    """Project the directory, not record contents; never invent empty fields."""
    if not isinstance(value, dict):
        return copy.deepcopy(value)
    result = {key: copy.deepcopy(child) for key, child in value.items()
              if key in {"counts", "round_range", "ok", "error", "warning"}}
    if isinstance(value.get("recent"), list):
        # Base instructions and current navigation state already accompany the
        # request. Their boilerplate indexes need not be repeated as history;
        # full records remain available through explicit memory queries.
        inline_kinds = {"global_prompt", "navigation_status", "round_prompt"}
        result["recent"] = [
            {key: copy.deepcopy(child) for key, child in record.items()
             if key in {"id", "record_id", "kind", "cycle", "source", "image_ids"}
             and child is not None and child != [] and child != {} and child != ""}
            if isinstance(record, dict) else copy.deepcopy(record) for record in value["recent"]
            if not isinstance(record, dict) or record.get("kind") not in inline_kinds]
    return result


def compact_navigation_state(value):
    """Keep decision state and session identity; the caller binds raw epochs."""
    if not isinstance(value, dict):
        return copy.deepcopy(value)
    source = copy.deepcopy(value)
    for key in ("images", "trajectory", "path", "planning_path"):
        source.pop(key, None)
    result = _lidar(source, {})
    if "map_session_id" in source:
        result["map_session_id"] = source["map_session_id"]
    return result


# Native Codex MCP already archives the complete runtime result before this
# projection. Keep this contract separate from the older SDK compactors above.
_CODEX_OBSERVATION_DIAGNOSTICS = {
    "source_topics",
    "source_grid_topic", "source_stamps_ns", "source_received_ages_s", "source_skew_s",
    "state_bridge_age_s", "state_source_age_s", "bridge_age_s", "observation_ages",
    "freshness_basis", "rendered_stamp_ns",
}
_CODEX_GEOMETRY_DIAGNOSTICS = _GRID_DEBUG | {
    "source_geometry", "grid_bounds_m", "grid_origin", "source_grid_topic",
    "source_grid_stamp_ns", "source_topics", "source_esdf_stamp_ns",
    "source_obstacles_stamp_ns", "obstacles_input_points", "obstacles_nonfinite_points",
    "obstacles_outside_grid", "obstacles_drawn_cells", "esdf_encoding",
    "layers_synchronized",
}
_CODEX_TRANSFORM_DIAGNOSTICS = {
    "source_resolution_m", "resolution_m", "background_rgb", "removed_pixels_uniform",
    "removed_pixel_count", "content_bbox_px", "padding_m", "min_window_m",
    "robot_context_m", "pixel_to_map", "pixel_to_source",
}
_CODEX_FALSE_STATE = {
    "ok", "fresh", "ready", "valid", "available", "connected", "navigation_state_ok",
    "navigation_ok", "navigable", "timestamp_valid",
}
_CODEX_UNKNOWN_STATE = {
    "command_outcome_unknown", "outcome_unknown", "transport_unknown", "may_have_applied",
}
_CODEX_SOURCE_GEOMETRY_FIELDS = {
    "xmin", "xmax", "ymin", "ymax", "width", "height", "plot_rect", "pixels_per_metre",
    "resolution_m", "grid_bounds_m", "grid_origin", "x_right", "y_up", "pixel_reference",
}


def _codex_plain_coordinate_table(value, name):
    """Known coordinate copies may go; new fields inside them stay visible."""
    if not isinstance(value, dict):
        return False
    if name == "grid_bounds_m":
        return set(value) <= {"xmin", "xmax", "ymin", "ymax"}
    if name == "grid_origin":
        return set(value) <= {"x", "y", "z"}
    return (set(value) <= _CODEX_SOURCE_GEOMETRY_FIELDS
            and all(_codex_plain_coordinate_table(child, key)
                    for key, child in value.items() if key in {"grid_bounds_m", "grid_origin"}))


def _codex_drop_coordinate_copies(result, value):
    for key in ("source_geometry", "grid_bounds_m", "grid_origin"):
        if key in value and _codex_plain_coordinate_table(value[key], key):
            result.pop(key, None)


def _codex_problem(value, in_health=False):
    """Do not shorten failed, stale or uncertain state, including nested state."""
    if isinstance(value, dict):
        for key, child in value.items():
            if key in _CODEX_FALSE_STATE and child is False:
                return True
            if key in _CODEX_UNKNOWN_STATE and child:
                return True
            if (key in {"error", "error_code", "failure_stage", "sensor_error"}
                    or isinstance(key, str) and key.endswith("_error")) and child:
                return True
            if key in {"outcome", "status"} and child in ("unknown", "error", "failed"):
                return True
            if _codex_problem(child, in_health or key == "health"):
                return True
        return False
    if isinstance(value, (list, tuple)):
        return any(_codex_problem(child, in_health) for child in value)
    return in_health and value is False


def _codex_geometry(value, observation):
    if not isinstance(value, dict):
        return value
    result = _without(value, _CODEX_GEOMETRY_DIAGNOSTICS)
    # A diagnostic table may acquire external warnings in a future producer.
    # Restore the whole table when its shape is no longer the known copy.
    for key in ("source_geometry", "grid_bounds_m", "grid_origin"):
        if key in value and not _codex_plain_coordinate_table(value[key], key):
            result[key] = value[key]
    # Legends and robot pixels are redundant only if the surviving copy
    # actually contains the same values. New warnings never disappear here.
    legend, shown_legend = result.get("legend"), observation.get("layer_legend")
    if (isinstance(legend, dict) and isinstance(shown_legend, dict)
            and all(key in shown_legend and shown_legend[key] == child for key, child in legend.items())):
        result.pop("legend")
    if ("robot_pixel" in result and "robot_pixel" in observation
            and result["robot_pixel"] == observation["robot_pixel"]):
        result.pop("robot_pixel")
    transform = result.get("view_transform")
    if isinstance(transform, dict):
        result["view_transform"] = _without(transform, _CODEX_TRANSFORM_DIAGNOSTICS)
    marker = result.get("robot_marker")
    if isinstance(marker, dict) and marker.get("drawn") is True:
        marker = dict(marker)
        for key, expected in (("color", "#449cff"), ("position_source", "navigation_state.pose"),
                              ("is_obstacle", False)):
            if marker.get(key) == expected:
                marker.pop(key, None)
        marker.pop("heading_tip_pixel", None)
        pose, pixel = observation.get("pose"), observation.get("robot_pixel")
        if (isinstance(pose, dict) and all(key in pose for key in ("x", "y"))
                and marker.get("position") == {"x": pose["x"], "y": pose["y"]}):
            marker.pop("position", None)
        if (isinstance(pixel, dict) and all(key in pixel for key in ("u", "v"))
                and marker.get("pixel") == [pixel["u"], pixel["v"]]):
            marker.pop("pixel", None)
        if ("pose_stamp_ns" in observation
                and marker.get("pose_stamp_ns") == observation["pose_stamp_ns"]):
            marker.pop("pose_stamp_ns", None)
        if any(isinstance(other, dict) and "yaw" in other and marker.get("yaw_rad") == other["yaw"]
               for other in (pose, pixel)):
            marker.pop("yaw_rad", None)
        result["robot_marker"] = marker
    return result


def _codex_observation(value):
    result = _without(value, _CODEX_OBSERVATION_DIAGNOSTICS)
    if isinstance(value.get("source_ages_s"), dict) and value["source_ages_s"]:
        # The individual source ages are more useful than their maximum.
        result.pop("source_age_s", None)
    if isinstance(value.get("geometry"), dict):
        _codex_drop_coordinate_copies(result, value)
        views = value.get("views")
        selected = value.get("view", "fused")
        if (isinstance(views, dict) and isinstance(selected, str) and set(views) == {selected}
                and views[selected] == value["geometry"]):
            result.pop("views", None)
        result["geometry"] = _codex_geometry(value["geometry"], value)
    return result


# Phone GPS / geographic coordinates reach the model as long-distance context; the
# manual states they drift and are not a basis for motion. Set
# LONGAN_MODEL_GEOLOCATION=0 to withhold them again. Archives always keep them.
_GEO_KEYS = frozenset({"location", "map_location", "coarse_location", "next_waypoint", "destination",
                       "target_waypoints", "origin", "center", "bounds", "anchor_source",
                       "effective_location_age_seconds", "effective_map_location_age_seconds"})


def _geolocation_exposed():
    import os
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


# ---- robot_status: the parts a model can ask for ---------------------------------
# The runtime always returns the whole status, so archives, the host and the
# motion bindings see everything. The model names the parts it wants; the same
# selection is applied here, where the reply is written for the model.
STATUS_SECTIONS = ("pose", "queue", "control", "sensors", "diagnostics", "readiness")
ARM_STATUS_SECTIONS = ("arm", "arm_joints")
DEFAULT_STATUS_SECTIONS = ("pose", "queue", "control")
# Keys of ``state`` by part. A key listed nowhere is shown with every selection,
# so a field a later producer adds is never hidden by this table.
_STATUS_STATE_KEYS = {
    "pose": {"pose", "map_session_id", "health", "lidar_available", "lidar_reason",
             "restored", "restore_pending", "restored_from_session"},
    "queue": {"waypoint_queue", "distances", "active_goal", "pending_goal", "last_goal", "planning_bounds_m"},
    "control": {"control", "manual_step", "manual_latched", "remote_active", "operator_paused",
                "active", "remaining_s", "deadline_monotonic_s", "direct_protocol", "motion_backend"},
    "diagnostics": {"frame_id", "units", "owner_id", "control_epoch", "bridge_session_id", "snapshot_id",
                    "bridge_age_s", "source_age_s", "observation_stamp_ns", "history", "observation_ages",
                    "session_lineage", "deferred_writes", "restore_count", "state_bridge_age_s",
                    "state_source_age_s", "source_topics", "source_stamps_ns", "source_ages_s", "source_skew_s",
                    "source_grid_topic", "esdf_reused", "esdf_age_s", "obstacles_age_s", "source_received_ages_s",
                    "synchronized", "esdf_snapshot_reused", "freshness_basis", "rendered_stamp_ns"},
}
# What the arm block says only when the arms need attention.
_STATUS_ARM_NOTABLE = ("fault", "hold", "controller_walking", "position_error", "reason")
# Facts that change what the model may do next. Each is shown with every
# selection while it holds, together with the fields that explain it.
_STATUS_NOTABLE = (
    ("lidar_available", False, ("lidar_reason",)),
    ("restored", True, ("restored_from_session",)),
    ("restore_pending", True, ()),
    ("manual_latched", True, ()),
    ("remote_active", True, ()),
    ("operator_paused", True, ()),
)


def status_sections(arm=False):
    """Names a model may pass as ``sections`` of robot_status."""
    return STATUS_SECTIONS[:3] + (ARM_STATUS_SECTIONS if arm else ()) + STATUS_SECTIONS[3:]


def default_status_sections(arm=False):
    return DEFAULT_STATUS_SECTIONS + (("arm",) if arm else ())


def _rounded(value, places=3):
    """Millimetres and thousandths of a radian are finer than anything measured here."""
    if isinstance(value, float):
        return round(value, places) if math.isfinite(value) else value
    if isinstance(value, dict):
        return {key: _rounded(child, places) for key, child in value.items()}
    if isinstance(value, list):
        return [_rounded(child, places) for child in value]
    return value


def _waiting_writes(state):
    writes = state.get("deferred_writes")
    return isinstance(writes, dict) and any(writes.get(key) for key in ("pending", "expired", "pending_ids"))


def _stopped_motion(receipt):
    return isinstance(receipt, dict) and receipt.get("status") in ("interrupted", "aborted", "rejected", "cancelled")


def _codex_status(result):
    """One robot status as the model asked for it.

    A status that reports a problem is returned whole and untouched, whatever
    was selected. A healthy one keeps the parts named in ``sections`` (the
    position, queue and control parts when none were named), every field this
    table does not know, and the token that binds a later motion to it.
    """
    state = result.get("state")
    if (result.get("ok") is not True or not isinstance(state, dict) or state.get("ok") is not True
            or _codex_problem(state) or result.get("controller_changed")
            or _codex_problem({key: result[key] for key in ("arm", "arm_joints") if key in result})):
        return result
    arm = result.get("arm")
    requested = result.get("sections")
    if isinstance(requested, (list, tuple)) and requested:
        selected = set(requested)
    else:
        selected = set(default_status_sections(isinstance(arm, dict)))
    shown = _codex_observation(state)
    if "diagnostics" in selected:
        shown.update((key, copy.deepcopy(state[key])) for key in _CODEX_OBSERVATION_DIAGNOSTICS if key in state)
    hidden = set().union(*(keys for name, keys in _STATUS_STATE_KEYS.items() if name not in selected))
    # Motion can be available again while its last request still carries a stop
    # reason. Retain that receipt, including its request ID, on narrow queries.
    for name in ("manual_step", "last_goal", "active_goal"):
        if _stopped_motion(state.get(name)):
            hidden.discard(name)
    control = state.get("control")
    if isinstance(control, dict):
        official = control.get("official")
        if (control.get("arm_available") is False or control.get("walking_available") is False
                or _stopped_motion(control.get("manual_step"))
                or isinstance(official, dict) and (official.get("arm_sdk_available") is False
                                                    or official.get("arm_velocity_inhibited") is True)):
            hidden.discard("control")
    if _waiting_writes(state):
        hidden.discard("deferred_writes")
    for key, value, related in _STATUS_NOTABLE:
        if state.get(key) is value:
            hidden.difference_update((key, *related))
    shown = {key: value for key, value in shown.items() if key not in hidden}
    if "last_goal" in shown and shown.get("active_goal") == shown["last_goal"]:
        shown.pop("last_goal")  # The same goal, word for word.
    view = {key: value for key, value in result.items() if key not in ("sections", "arm")}
    view["state"] = shown
    if isinstance(arm, dict) and ("arm" in selected or any(key in arm for key in _STATUS_ARM_NOTABLE)
                                  or arm.get("state") == "unavailable" or arm.get("arm_sdk_available") is False):
        view["arm"] = arm
    elif arm is not None and not isinstance(arm, dict):
        view["arm"] = arm
    return _rounded(view)


def compact_codex_result(tool, data):
    """Detach native MCP presentation without changing bindings or archives.

    Only healthy fused observations and status state lose known diagnostics,
    and a healthy status shows the parts the model selected. Action receipts,
    other sources, unknown fields and any uncertain result remain complete.
    Image blocks are transported separately and untouched.
    """
    result = copy.deepcopy(data)
    if tool in {"robot_observe", "set_phone_navigation_view"} and not _geolocation_exposed():
        result = strip_geolocation(result)
    if tool == "robot_status":
        return _codex_status(result) if isinstance(result, dict) else result
    if (not isinstance(result, dict) or result.get("ok") is not True
            or _codex_problem(result)):
        return result
    if tool == "robot_observe" and isinstance(result.get("observations"), list):
        result["observations"] = [
            _codex_observation(value)
            if isinstance(value, dict) and value.get("source") == "map_fused"
            and value.get("ok") is True else value
            for value in result["observations"]]
        if isinstance(result.get("robot"), dict):
            # The state attached by include_state reads like a robot_status without a selection.
            result["robot"] = _codex_status(result["robot"])
    return result
