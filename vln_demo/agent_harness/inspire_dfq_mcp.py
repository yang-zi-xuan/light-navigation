"""Independent stdio/CLI adapter for the Inspire DFQ position controller."""
from __future__ import annotations

import argparse
import asyncio
import copy
import json
import math
import os
import signal
import sys

from jsonschema import Draft202012Validator
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ListToolsResult, TextContent, Tool, ToolAnnotations

from . import inspire_hand_mcp as _hand_mcp
from .inspire_dfq_broker import BrokerClient


INSTRUCTIONS = """因时 RH56DFQ 独立手指接口。默认只读，启动参数 --actuate 启用动作。
多个进程可共享左右手。move 发送六轴目标，顺序为小指、无名指、中指、食指、拇指弯曲、拇指旋转，均为 0–1000。
前五轴 0 为收拢端，1000 为伸展端。thumb_rotation 控制拇指侧摆。
move_axis 发送单轴目标，食指张开时可自动移动拇指让路。duration_s 是每段动作（含最终目标）的到位等待上限，默认 2 秒。
stop 尝试保持当前实测位置，可指定手或单指。动作等待实测到位后返回简短回执；completed=true 才表示完成，超时、被替换或失败会明确返回，写入成功不等于到位。
每个新动作使用唯一 request_id。重发相同请求使用原 ID，以免重复执行。状态 255 表示该轴未报告。
"""

_NAMES = {"inspire_dfq_" + operation: "inspire_hand_" + operation
          for operation in ("state", "move", "stop")}
_DESCRIPTIONS = {
    "state": "RH56DFQ 实测角度、温度及原始电流/力数据。状态 255 表示该轴未报告。side 默认 both。",
    "move": "发送一只手的六轴目标并等待实测到位回执，顺序为小指、无名指、中指、食指、拇指弯曲、拇指旋转。需启用 --actuate。",
    "stop": "保持当前位置并返回实测保持确认。side 默认 both；指定单手时可用 finger 只保持该指。需启用 --actuate。",
}
TOOLS = {}
for _name, _old_name in _NAMES.items():
    _definition = copy.deepcopy(_hand_mcp.TOOLS[_old_name])
    _definition["description"] = _DESCRIPTIONS[_name.removeprefix("inspire_dfq_")]
    TOOLS[_name] = _definition
_FINGERS = ("pinky", "ring", "middle", "index", "thumb_bend", "thumb_rotation")
_stop_schema = TOOLS["inspire_dfq_stop"]["inputSchema"]
_stop_schema["properties"]["finger"] = {"type": "string", "enum": list(_FINGERS)}
_stop_schema["allOf"] = [{"if": {"required": ["finger"]}, "then": {
    "required": ["side"], "properties": {"side": {"enum": ["left", "right"]}}}}]
_move_properties = TOOLS["inspire_dfq_move"]["inputSchema"]["properties"]
_angle_direction = "弯曲轴 0 为收拢端，1000 为伸展端。thumb_rotation 控制拇指侧摆。"
_move_properties["angles"]["description"] = "依次为小指、无名指、中指、食指、拇指弯曲、拇指旋转。" + _angle_direction
_move_properties["duration_s"].update(default=2.0, description="每段动作（含最终目标）的到位等待上限，单位秒，默认 2 秒。")
TOOLS["inspire_dfq_move_axis"] = {
    "description": "给 finger 指定的轴发送 0–1000 的整数目标 angle 并等待实测到位回执。食指路径受阻时可先移动拇指让路。需启用 --actuate。",
    "read_only": False,
    "inputSchema": {
        "type": "object",
        "properties": {
            **{key: copy.deepcopy(_move_properties[key])
               for key in ("request_id", "reason", "side")},
            "duration_s": copy.deepcopy(_move_properties["duration_s"]),
            "finger": {"type": "string", "enum": list(_FINGERS)},
            "angle": {**_move_properties["angles"]["items"], "description": _angle_direction},
        },
        "required": ["request_id", "reason", "side", "finger", "angle"],
        "additionalProperties": False,
    },
}
_VALIDATORS = {name: Draft202012Validator(tool["inputSchema"]) for name, tool in TOOLS.items()}


def valid_arguments(name, arguments):
    return (name in TOOLS and isinstance(arguments, dict)
            and _VALIDATORS[name].is_valid(arguments)
            and all(type(angle) is int for angle in arguments.get("angles", ()))
            and ("angle" not in arguments or type(arguments["angle"]) is int)
            and math.isfinite(arguments.get("duration_s", 2.0)))


async def dispatch_tool(client, name, arguments):
    if name not in TOOLS:
        return {"ok": False, "error": "unknown_tool"}
    if not valid_arguments(name, arguments):
        return {"ok": False, "error": "invalid_arguments"}
    try:
        return await client.call(name, arguments)
    except (OSError, ValueError, RuntimeError) as exc:
        return {"ok": False, "error": "hand_interface_error", "detail": str(exc)}


def create_server(controller):
    async def list_tools(ctx, params):
        return ListToolsResult(tools=[Tool(
            name=name, description=definition["description"], inputSchema=definition["inputSchema"],
            annotations=ToolAnnotations(readOnlyHint=definition["read_only"],
                                        destructiveHint=not definition["read_only"],
                                        idempotentHint=True, openWorldHint=False))
            for name, definition in TOOLS.items()])

    async def call_tool(ctx, params):
        data = await dispatch_tool(controller, params.name, params.arguments or {})
        if data is None:
            data = {"ok": False, "status": "outcome_unknown", "completed": False,
                    "outcome_unknown": True, "error": "missing_completion_receipt"}
        if params.name != "inspire_dfq_state":
            data = {key: value for key, value in data.items() if key in (
                "ok", "request_id", "side", "finger", "status", "completed", "reached",
                "accepted", "angle_acknowledged", "physical_hold_confirmed", "error", "outcome_unknown")}
            data.setdefault("request_id", (params.arguments or {}).get("request_id"))
            data.setdefault("completed", False)
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(
            data, ensure_ascii=False, allow_nan=False, separators=(",", ":")))],
            isError=not bool(data.get("ok")))

    return Server("inspire-dfq", version="0.1.0", instructions=INSTRUCTIONS,
                  get_tool_input_schema=lambda name: TOOLS.get(name, {}).get("inputSchema"),
                  on_list_tools=list_tools, on_call_tool=call_tool)


async def serve(controller):
    loop = asyncio.get_running_loop()
    task = asyncio.current_task()
    stopping = False

    def shutdown():
        nonlocal stopping
        if not stopping:
            stopping = True
            task.cancel()

    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, shutdown)
    reader = asyncio.StreamReader(limit=2 ** 20)
    pipe = os.fdopen(os.dup(sys.stdin.fileno()), "rb", buffering=0)
    transport = None
    try:
        transport, _ = await loop.connect_read_pipe(lambda: asyncio.StreamReaderProtocol(reader), pipe)

        class Input:
            def __aiter__(self):
                return self

            async def __anext__(self):
                line = await reader.readline()
                if not line:
                    raise StopAsyncIteration
                return line.decode("utf-8", errors="replace")

        server = create_server(controller)
        async with stdio_server(stdin=Input()) as (read_stream, write_stream):
            await server.run(read_stream, write_stream, server.create_initialization_options())
    finally:
        stopping = True
        if transport is not None:
            transport.close()
        else:
            pipe.close()
        for sig in (signal.SIGTERM, signal.SIGINT):
            loop.remove_signal_handler(sig)


def parser():
    result = argparse.ArgumentParser(description="Independent RH56DFQ MCP/CLI; read-only by default.")
    result.add_argument("--left-port", help="Explicit left serial port; verify wiring, prefer a stable by-id/by-path.")
    result.add_argument("--right-port", help="Explicit right port; must be a different real serial device.")
    result.add_argument("--left-id", type=int, default=1)
    result.add_argument("--right-id", type=int, default=1)
    result.add_argument("--actuate", action="store_true", help="Explicitly allow finger writes; startup sends no motion.")
    result.add_argument("--state-dir", help="Shared DFQ controller state directory.")
    result.add_argument("--force-limit", type=int, default=100, help="Raw protocol cap, not newtons (default 100).")
    result.add_argument("--finger-force", type=int, metavar="RAW",
                        help="Closing force threshold for each axis of both hands (1..1000). "
                             "If omitted, --force-limit applies.")
    result.add_argument("--speed-limit", type=int, default=100, help="Raw protocol cap, not radians/second (default 100).")
    action = result.add_mutually_exclusive_group()
    action.add_argument("--status", action="store_true", help="Print read-only JSON state and exit.")
    action.add_argument("--move", choices=("left", "right"), help="Move to a hand target and return measured completion.")
    action.add_argument("--stop", choices=("left", "right", "both"), help="Cancel and request measured-position hold, then exit.")
    target = result.add_mutually_exclusive_group()
    target.add_argument("--angles", nargs=6, type=int, metavar="RAW", help="Six target integers, each 0..1000, for --move.")
    target.add_argument("--finger", choices=_FINGERS, help="Axis for --move or --stop left/right. An index move may first move the thumb for clearance.")
    result.add_argument("--angle", type=int, metavar="RAW", help="One target integer, 0..1000; required with --move --finger, forbidden for --stop.")
    result.add_argument("--request-id", help="Unique ID for --move/--stop.")
    result.add_argument("--reason", help="Reason for --move/--stop.")
    result.add_argument("--duration-s", type=float, help="Seconds to confirm each movement, including the final target (0.5..15, default 2).")
    return result


def main(argv=None):
    arg_parser = parser()
    args = arg_parser.parse_args(argv)
    if args.move or args.stop:
        if not args.request_id or not args.reason:
            arg_parser.error("--move/--stop require --request-id and --reason")
    elif args.request_id is not None or args.reason is not None:
        arg_parser.error("--request-id/--reason require --move or --stop")
    if args.move:
        if args.angles is None and args.finger is None:
            arg_parser.error("--move requires either --angles or --finger with --angle")
        if args.finger is not None and args.angle is None:
            arg_parser.error("--finger requires --angle")
        if args.finger is None and args.angle is not None:
            arg_parser.error("--angle requires --finger")
    elif args.stop:
        if any(value is not None for value in (args.angles, args.angle, args.duration_s)):
            arg_parser.error("--angles/--angle/--duration-s require --move")
        if args.finger is not None and args.stop == "both":
            arg_parser.error("--stop --finger requires side left or right")
    elif any(value is not None for value in (args.angles, args.finger, args.angle, args.duration_s)):
        arg_parser.error("--angles/--finger/--angle/--duration-s require --move")
    operation, request = None, {}
    if args.status:
        operation = "state"
    elif args.move:
        operation = "move_axis" if args.finger is not None else "move"
        request = {"side": args.move, "request_id": args.request_id,
                   "reason": args.reason, "duration_s": 2.0 if args.duration_s is None else args.duration_s}
        if args.finger is not None:
            request.update(finger=args.finger, angle=args.angle)
        else:
            request["angles"] = args.angles
    elif args.stop:
        operation = "stop"
        request = {"side": args.stop, "request_id": args.request_id, "reason": args.reason}
        if args.finger is not None:
            request["finger"] = args.finger
    options = {name: getattr(args, name) for name in (
        "left_port", "right_port", "left_id", "right_id", "actuate", "state_dir",
        "force_limit", "finger_force", "speed_limit")}
    controller = BrokerClient(**options)
    if operation:
        data = asyncio.run(dispatch_tool(controller, "inspire_dfq_" + operation, request))
        if data is None:
            return 0
        print(json.dumps(data, ensure_ascii=False, allow_nan=False))
        return 0 if data.get("ok") else 1
    try:
        asyncio.run(serve(controller))
    except (asyncio.CancelledError, KeyboardInterrupt):
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
