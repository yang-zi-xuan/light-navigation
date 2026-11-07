"""Small, model-independent tool contract shared by MCP and the CLI."""
from __future__ import annotations

import math
from jsonschema import Draft202012Validator

from .navigation_manual import tool_description


SOURCES = ["phone", "phone_hd", "pocket3", "pocket3_hd", "depth", "color",
           "route", "route_map", "route_screen", "camera_state"]
ID = {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,80}$"}
NUMBER = {"type": "number"}
REASON = {"type": "string", "minLength": 1, "maxLength": 500}
BINDING = {"request_id": ID, "observation_token": ID, "reason": REASON}
POINT = {"waypoint_id": ID, "x": NUMBER, "y": NUMBER, "yaw_deg": NUMBER}

PHONE_POINT = {"type": "object", "properties": {
    "longitude": {"type": "number", "minimum": -180, "maximum": 180},
    "latitude": {"type": "number", "minimum": -90, "maximum": 90},
    "name": {"type": "string", "maxLength": 256}},
    "required": ["longitude", "latitude"], "additionalProperties": False}


def spec(description, properties, required=(), read_only=False):
    return {"description": description, "read_only": read_only,
            "inputSchema": {"type": "object", "properties": properties,
                            "required": list(required), "additionalProperties": False}}


TOOLS = {
    "set_phone_navigation_view": spec(
        tool_description("set_phone_navigation_view"),
        {"request_id": ID, "zoom": {"type": "number", "minimum": .125, "maximum": 8, "default": 1},
         "offset_east_m": {"type": "number", "minimum": -50000, "maximum": 50000, "default": 0},
         "offset_north_m": {"type": "number", "minimum": -50000, "maximum": 50000, "default": 0},
         "source": {"type": "string", "enum": ["route_map", "route_screen"], "default": "route_map"}},
        ["request_id"]),
    "set_phone_navigation_target": spec(
        tool_description("set_phone_navigation_target"),
        {"request_id": ID, "coordinate_system": {"type": "string", "enum": ["gcj02"]},
         "destination": PHONE_POINT,
         "waypoints": {"type": "array", "items": PHONE_POINT, "maxItems": 8},
         "start_navigation": {"type": "boolean", "default": False}},
        ["request_id", "coordinate_system", "destination"]),
    "robot_status": spec(
        tool_description("robot_status"),
        {"detail": {"type": "boolean", "default": False}}, read_only=True),
    "robot_observe": spec(
        tool_description("robot_observe"),
        {"sources": {"type": "array", "items": {"type": "string", "enum": SOURCES},
                     "minItems": 1, "maxItems": 3, "uniqueItems": True},
         "include_state": {"type": "boolean", "default": False}}, ["sources"], True),
    "robot_move": spec(
        tool_description("robot_move"),
        {**BINDING, **{k: {"type": "number", "minimum": -1, "maximum": 1} for k in ("lx", "ly", "rx")},
         "duration_s": {"type": "number", "minimum": 0.1, "maximum": 5}},
        [*BINDING, "lx", "ly", "rx", "duration_s"]),
    "robot_goal": spec(
        tool_description("robot_goal"),
        {**BINDING, "x": NUMBER, "y": NUMBER, "yaw_deg": NUMBER}, ["request_id", "reason", "x", "y"]),
    "robot_set_final": spec(
        tool_description("robot_set_final"),
        {**BINDING, **POINT, "clear_intermediates": {
            "type": "boolean", "description": "Explicit route choice: true clears prior intermediates; false retains them in order."}},
        ["request_id", "reason", "waypoint_id", "x", "y", "clear_intermediates"]),
    "robot_append_final": spec(
        tool_description("robot_append_final"),
        {**BINDING, **POINT}, ["request_id", "reason", "waypoint_id", "x", "y"]),
    "robot_add_waypoint": spec(
        tool_description("robot_add_waypoint"),
        {**BINDING, **POINT, "before_id": ID}, ["request_id", "reason", "waypoint_id", "x", "y"]),
    "robot_remove_waypoints": spec(
        tool_description("robot_remove_waypoints"),
        {**BINDING, "ids": {"type": "array", "items": ID, "minItems": 1,
                             "maxItems": 4, "uniqueItems": True}}, ["request_id", "reason", "ids"]),
    "robot_query": spec(
        tool_description("robot_query"),
        {"request_id": ID}, ["request_id"], True),
    "robot_stop": spec(
        tool_description("robot_stop"),
        {"reason": REASON}, ["reason"]),
    "robot_camera": spec(
        tool_description("robot_camera"),
        {"request_id": ID, "pan_deg": NUMBER, "tilt_deg": NUMBER,
         "resolution": {"type": "string", "enum": ["low", "hd", "both"]}},
        ["request_id", "pan_deg", "tilt_deg", "resolution"]),
    "set_pocket3_control": spec(
        tool_description("set_pocket3_control"),
        {"request_id": ID, "control": {"type": "string", "enum": ["pan_deg", "tilt_deg", "zoom_ratio", "zoom_raw"]},
         "value": NUMBER}, ["request_id", "control", "value"]),
}


def validate(name, arguments):
    if name not in TOOLS:
        raise ValueError("unknown_tool")
    Draft202012Validator(TOOLS[name]["inputSchema"]).validate(arguments)

    def finite(value):
        if isinstance(value, float) and not math.isfinite(value):
            raise ValueError("non_finite_number")
        if isinstance(value, dict):
            for item in value.values():
                finite(item)
        elif isinstance(value, list):
            for item in value:
                finite(item)
    finite(arguments)
