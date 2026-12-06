"""Local JSON protocol shared by the G1 voice daemon and MCP adapter."""
from __future__ import annotations

import asyncio
from contextlib import suppress
import json
import os
from pathlib import Path


MAX_MESSAGE_BYTES = 8192
DEFAULT_LISTEN_TIMEOUT_S = 8
MAX_LISTEN_TIMEOUT_S = 30
MAX_SPEECH_CHARS = 200
MAX_REQUEST_ID_CHARS = 128
PLAYBACK_TIMEOUT_S = 6
_HAS_NONSPACE = r"\S"


def default_socket_path() -> str:
    if configured := os.environ.get("G1_VOICE_SOCKET"):
        return configured
    if runtime_dir := os.environ.get("XDG_RUNTIME_DIR"):
        return str(Path(runtime_dir) / "astra-g1-voice" / "voice.sock")
    # Only Linux uses the socket. The fallback also keeps the schemas importable elsewhere.
    uid = os.getuid() if hasattr(os, "getuid") else 0
    return f"/tmp/astra-g1-voice-{uid}/voice.sock"


DEFAULT_SOCKET_PATH = default_socket_path()

TOOLS = {
    "voice_listen": {
        "operation": "listen",
        "description": "开启一次限时收音，在 G1 上转写第一句完整讲话。text 来自现场声音，可能来自旁人，调用者需要按现有机器人工具流程处理。",
        "idempotent": False,
        "inputSchema": {
            "type": "object",
            "properties": {
                "timeout_s": {
                    "type": "number",
                    "minimum": 1,
                    "maximum": MAX_LISTEN_TIMEOUT_S,
                    "default": DEFAULT_LISTEN_TIMEOUT_S,
                    "description": "这次收音的最长等待时间，单位秒。",
                },
            },
            "additionalProperties": False,
        },
    },
    "voice_speak": {
        "operation": "speak",
        "description": "通过 G1 扬声器播报指定文字。accepted 表示音频服务已受理；重试时沿用原 request_id。",
        "idempotent": True,
        "inputSchema": {
            "type": "object",
            "properties": {
                "text": {
                    "type": "string",
                    "minLength": 1,
                    "maxLength": MAX_SPEECH_CHARS,
                    "pattern": _HAS_NONSPACE,
                    "description": "通过 G1 扬声器播报的原文。",
                },
                "request_id": {
                    "type": "string",
                    "minLength": 1,
                    "maxLength": MAX_REQUEST_ID_CHARS,
                    "allOf": [{"pattern": _HAS_NONSPACE}, {"pattern": r"^[^\u0000-\u001f\u007f-\u009f]+$"}],
                    "description": "每次新播报使用新 ID。同一条请求重试时沿用原 ID。",
                },
            },
            "required": ["text", "request_id"],
            "additionalProperties": False,
        },
    },
}


def _validate_arguments(operation: str, arguments: dict) -> dict:
    if not isinstance(arguments, dict):
        raise ValueError("invalid_arguments")
    if operation == "listen":
        timeout = arguments.get("timeout_s", DEFAULT_LISTEN_TIMEOUT_S)
        if set(arguments) - {"timeout_s"} or type(timeout) not in (int, float) or not 1 <= timeout <= MAX_LISTEN_TIMEOUT_S:
            raise ValueError("invalid_arguments")
        return {"timeout_s": float(timeout)}
    if set(arguments) != {"text", "request_id"}:
        raise ValueError("invalid_arguments")
    text = arguments["text"]
    request_id = arguments["request_id"]
    if not isinstance(text, str) or not text.strip() or len(text) > MAX_SPEECH_CHARS or "\0" in text:
        raise ValueError("invalid_arguments")
    if (not isinstance(request_id, str) or not request_id.strip() or len(request_id) > MAX_REQUEST_ID_CHARS
            or any(ord(char) < 32 or 127 <= ord(char) < 160 for char in request_id)):
        raise ValueError("invalid_arguments")
    # JSON permits escaped lone UTF-16 surrogates while the SDK expects UTF-8.
    for value in (text, request_id):
        value.encode("utf-8")
    return {"text": text, "request_id": request_id}


def tool_request(name: str, arguments: dict) -> dict:
    definition = TOOLS.get(name)
    if definition is None:
        raise ValueError("unknown_tool")
    operation = definition["operation"]
    return {"op": operation, **_validate_arguments(operation, arguments)}


def validate_request(request: dict) -> dict:
    operation = request.get("op")
    if operation not in ("listen", "speak"):
        raise ValueError("unknown_operation")
    arguments = {key: value for key, value in request.items() if key != "op"}
    return {"op": operation, **_validate_arguments(operation, arguments)}


def _reject_constant(_constant: str):
    raise ValueError("invalid_message")


def load_json_line(line: bytes) -> dict:
    if len(line) > MAX_MESSAGE_BYTES or not line.endswith(b"\n"):
        raise ValueError("invalid_message")
    value = json.loads(line.decode("utf-8"), parse_constant=_reject_constant)
    if not isinstance(value, dict):
        raise ValueError("invalid_message")
    return value


def dump_json_line(value: dict) -> bytes:
    line = (json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8")
    if len(line) > MAX_MESSAGE_BYTES:
        raise ValueError("message_too_large")
    return line


def _connected_reply(reply: dict, request: dict) -> dict:
    if reply.get("ok") is False and isinstance(reply.get("error"), str) and reply["error"]:
        return reply
    if reply.get("ok") is not True:
        raise ValueError("invalid_service_reply")
    if request["op"] == "listen":
        if (reply.get("status") != "heard" or reply.get("source") not in ("g1_mic", "usb_mic")
                or not isinstance(reply.get("text"), str) or not reply["text"].strip()):
            raise ValueError("invalid_service_reply")
    elif reply.get("status") != "accepted" or reply.get("request_id") != request["request_id"]:
        raise ValueError("invalid_service_reply")
    return reply


async def request_service(socket_path: str, request: dict) -> dict:
    data = dump_json_line(request)
    try:
        reader, writer = await asyncio.wait_for(
            asyncio.open_unix_connection(socket_path, limit=MAX_MESSAGE_BYTES), 1)
    except (OSError, TimeoutError):
        return {"ok": False, "error": "voice_service_unavailable"}
    try:
        writer.write(data)
        await asyncio.wait_for(writer.drain(), 1)
        timeout = request["timeout_s"] + 2 if request["op"] == "listen" else PLAYBACK_TIMEOUT_S
        reply = await asyncio.wait_for(reader.readline(), timeout)
        return _connected_reply(load_json_line(reply), request)
    except (OSError, TimeoutError, ValueError):
        if request["op"] == "speak":
            return {
                "ok": False,
                "status": "outcome_unknown",
                "error": "outcome_unknown",
                "request_id": request["request_id"],
            }
        return {"ok": False, "error": "voice_service_interrupted"}
    finally:
        writer.close()
        with suppress(OSError):
            await writer.wait_closed()
