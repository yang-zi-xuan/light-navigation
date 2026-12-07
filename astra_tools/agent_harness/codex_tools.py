"""Model-facing LightNav tool schemas shared by the MCP server and CLI."""

from jsonschema import Draft202012Validator

from .config import RGB_CAMERA_OPERATIONS
from .lightnav import NAVIGATION_CAMERAS
from .navigation_manual import tool_description
from .pocket_camera import active_pocket_camera


POCKET_SOURCES = {
    "pocket3": ["pocket3", "pocket3_hd", "camera_state"],
    "pocket4": ["pocket4", "pocket4_hd", "camera_state"],
    "none": [],
}
ID = {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,80}$"}
REASON = {"type": "string", "minLength": 1, "maxLength": 500}
NAVIGATION_INSTRUCTION = {"type": "string", "minLength": 1, "maxLength": 2000}


def spec(name, handler, properties, required=(), *, read_only=False):
    return {
        "description": tool_description(name),
        "read_only": read_only,
        "handler": handler,
        "inputSchema": {
            "type": "object", "properties": properties,
            "required": list(required), "additionalProperties": False,
        },
    }


def catalogue(camera=None):
    camera = camera or active_pocket_camera()
    sources = ["phone", "phone_hd", "depth", "color", "insta360", "insta360_video", *POCKET_SOURCES[camera]]
    tools = {
        "navigation_observe": spec("navigation_observe", "observe", {
            "sources": {"type": "array", "items": {"type": "string", "enum": sources},
                        "minItems": 1, "maxItems": len(sources), "uniqueItems": True},
            "include_state": {"type": "boolean", "default": False},
        }, ["sources"], read_only=True),
        "navigation_status": spec("navigation_status", "status", {}, read_only=True),
        "navigation_submit": spec("navigation_submit", "navigate", {
            "instruction": NAVIGATION_INSTRUCTION,
            "source": {"type": "string", "enum": list(NAVIGATION_CAMERAS), "default": "phone",
                       "description": "持续导航输入。phone 为胸前手机，insta360 为机身前向居中的拼接全景视频。"},
        }, ["instruction"]),
        "navigation_query": spec("navigation_query", "query", {"request_id": ID}, ["request_id"], read_only=True),
        "navigation_stop": spec("navigation_stop", "stop", {"reason": REASON}, ["reason"]),
    }
    return sources, tools


ACTIVE_POCKET_CAMERA = active_pocket_camera()
SOURCES, TOOLS = catalogue(ACTIVE_POCKET_CAMERA)
NAVIGATION_IMAGE_SOURCES = tuple(source for source in SOURCES if source in RGB_CAMERA_OPERATIONS)


def validate(name, arguments):
    if name not in TOOLS:
        raise ValueError("unknown_tool")
    definition = TOOLS[name]
    Draft202012Validator(definition["inputSchema"]).validate(arguments)
    if any(isinstance(value, str) and not value.strip() for value in arguments.values()):
        raise ValueError("empty_argument")
    return definition["handler"]
