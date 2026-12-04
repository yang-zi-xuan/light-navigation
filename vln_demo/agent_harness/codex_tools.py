"""Model-facing LightNav tool schemas shared by the MCP server and CLI."""

import math

from jsonschema import Draft202012Validator

from .navigation_manual import tool_description
from .pocket_camera import active_pocket_camera


POCKET_SOURCES = {
    "pocket3": ["pocket3", "pocket3_hd", "camera_state"],
    "pocket4": ["pocket4", "pocket4_hd", "camera_state"],
    "none": [],
}
ID = {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,80}$"}
REASON = {"type": "string", "minLength": 1, "maxLength": 500}


def spec(name, properties, required=(), *, read_only=False):
    return {
        "description": tool_description(name),
        "read_only": read_only,
        "inputSchema": {
            "type": "object", "properties": properties,
            "required": list(required), "additionalProperties": False,
        },
    }


def catalogue(camera=None):
    camera = camera or active_pocket_camera()
    sources = ["phone", "phone_hd", "depth", "color", *POCKET_SOURCES[camera]]
    tools = {
        "robot_observe": spec("robot_observe", {
            "sources": {"type": "array", "items": {"type": "string", "enum": sources},
                        "minItems": 1, "maxItems": 3, "uniqueItems": True},
            "include_state": {"type": "boolean", "default": False},
        }, ["sources"], read_only=True),
        "robot_status": spec("robot_status", {}, read_only=True),
        "robot_navigate": spec("robot_navigate", {
            "instruction": {"type": "string", "minLength": 1, "maxLength": 2000},
            "observation_token": ID,
        }, ["instruction", "observation_token"]),
        "robot_query": spec("robot_query", {"request_id": ID}, ["request_id"], read_only=True),
        "robot_stop": spec("robot_stop", {"reason": REASON}, ["reason"]),
    }
    return sources, tools


ACTIVE_POCKET_CAMERA = active_pocket_camera()
SOURCES, TOOLS = catalogue(ACTIVE_POCKET_CAMERA)


def validate(name, arguments):
    if name not in TOOLS:
        raise ValueError("unknown_tool")
    Draft202012Validator(TOOLS[name]["inputSchema"]).validate(arguments)
    if any(isinstance(value, str) and not value.strip() for value in arguments.values()):
        raise ValueError("empty_argument")
