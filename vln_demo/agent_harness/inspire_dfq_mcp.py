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

import anyio
from jsonschema import Draft202012Validator
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ListToolsResult, TextContent, Tool, ToolAnnotations

from . import inspire_hand_mcp as _hand_mcp


INSTRUCTIONS = """因时 RH56DFQ 独立手指接口。默认只读，启动参数 --actuate 启用动作。
左右手分别使用已核实的独立串口和设备 ID，每个串口只供一个手部进程使用。
controller_in_use 表示另一个客户端已连接，继续用该客户端，或断开它并重新连接本手部工具。
move 发送整手六轴目标。angles 顺序为小指、无名指、中指、食指、拇指弯曲、拇指旋转，均取 0–1000 的协议整数。
小指到食指以及拇指弯曲轴随数值增大而伸展，0 为收拢端，1000 为伸展端。thumb_rotation 单独控制拇指侧摆。
move_axis 发送单轴目标。请求使用当前硬件反馈检查设备故障、过温和保护状态，并应用配置的速度和力限。
设备确认写入最终目标后，move 和 move_axis 返回 status=sent、reached=null。实际指位可随时用 state 读取。
每个新目标使用新的 request_id，先前动作超时、保持未确认或串口回执未知都不会阻挡新请求。
重复提交同一 ID 的相同请求只返回原回执。客户端丢失回复时，用 query 和原 ID 查询那次写入。
食指张开受阻时，move_axis 可先移动拇指让路，根据实测姿态重新检查路径后再发送食指目标。
duration_s 只用于等待本次规划中的拇指让路，每段默认 2 秒。planned_steps 给出计划，找不到路径时返回 index_path_blocked。
stop 显式尝试保持实测位置，physical_hold_confirmed 表示反馈确认保持。可对一只手指定 finger，仅保持该指。
原始状态 255 表示硬件未报告该轴状态。设备可继续执行最后写入的目标并保持受力。
回执持久保存在独立目录，并绑定串口和设备 ID。
"""

_NAMES = {"inspire_dfq_" + operation: "inspire_hand_" + operation
          for operation in ("state", "move", "stop", "query")}
_DESCRIPTIONS = {
    "state": "只读检查 RH56DFQ 实测角度、错误、温度及原始电流/力反馈。先核对 actuate、目标手的 available 和 positions。按键是否被触动需要独立的接触证据。状态 255 表示该轴未报告。side 默认 both。",
    "move": "向一只 RH56DFQ 发送六轴目标。angles 依次为小指、无名指、中指、食指、拇指弯曲、拇指旋转。设备确认写入后返回 status=sent、reached=null。下一个目标可用新的 request_id 直接发送。需启用 --actuate。",
    "stop": "取消 RH56DFQ 当前等待，再尝试保持实测位置。side默认both；可在side为left/right时指定finger，只保持该指，其余角度目标不变。省略finger保留整手停止。需显式--actuate；固件保护、错误和温度检查仍启用。检查physical_hold_confirmed 确认保持结果。",
    "query": "用原 request_id 只读查询那次请求的回执，包括已发送、写入错误或结果未知等记录。当前实测指位使用 state 查询。",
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
_STOP_VALIDATOR = Draft202012Validator(_stop_schema)
_move_properties = TOOLS["inspire_dfq_move"]["inputSchema"]["properties"]
_angle_direction = "弯曲轴 0 为收拢端，1000 为伸展端。thumb_rotation 控制拇指侧摆。"
_move_properties["angles"]["description"] = "依次为小指、无名指、中指、食指、拇指弯曲、拇指旋转。" + _angle_direction
_move_properties["duration_s"].update(default=2.0, description="整手发送时可省略。此参数仅用于单轴食指绕行。")
TOOLS["inspire_dfq_move_axis"] = {
    "description": "给 finger 指定的轴发送 0–1000 的整数目标 angle。食指路径受阻时可先移动拇指让路。设备确认写入最终目标后返回 status=sent、reached=null。新请求独立发送。需启用 --actuate。",
    "read_only": False,
    "inputSchema": {
        "type": "object",
        "properties": {
            **{key: copy.deepcopy(_move_properties[key])
               for key in ("request_id", "reason", "side")},
            "duration_s": {**_move_properties["duration_s"], "description": "等待每段拇指让路动作的最长秒数，默认 2 秒。"},
            "finger": {"type": "string", "enum": list(_FINGERS)},
            "angle": {**_move_properties["angles"]["items"], "description": _angle_direction},
        },
        "required": ["request_id", "reason", "side", "finger", "angle"],
        "additionalProperties": False,
    },
}
_AXIS_VALIDATOR = Draft202012Validator(TOOLS["inspire_dfq_move_axis"]["inputSchema"])


async def dispatch_tool(controller, name, arguments):
    """Reuse the existing schema/type validation without changing its globals."""
    if controller is None and name in TOOLS:
        return {"ok": False, "error": "controller_in_use", "dispatched": False,
                "hint": "另一个客户端已连接灵巧手。请使用原客户端，或断开原客户端的 inspire_dfq，再重新连接本手部工具。"}
    if name == "inspire_dfq_stop" and isinstance(arguments, dict) and "finger" in arguments:
        if next(_STOP_VALIDATOR.iter_errors(arguments), None) is not None:
            return {"ok": False, "error": "invalid_arguments", "dispatched": False}
        try:
            return await asyncio.to_thread(controller.stop_axis, **arguments)
        except (ValueError, TypeError) as exc:
            return {"ok": False, "error": "invalid_hand_request", "detail": str(exc)}
        except (OSError, RuntimeError) as exc:
            return {"ok": False, "error": "hand_interface_error", "detail": str(exc),
                    "outcome_unknown": True}
    if name == "inspire_dfq_move_axis":
        if (not isinstance(arguments, dict) or
                next(_AXIS_VALIDATOR.iter_errors(arguments), None) is not None or
                not math.isfinite(arguments.get("duration_s", 2.0))):
            return {"ok": False, "error": "invalid_arguments", "dispatched": False}
        try:
            return await asyncio.to_thread(controller.move_axis, **arguments)
        except (ValueError, TypeError) as exc:
            return {"ok": False, "error": "invalid_hand_request", "detail": str(exc)}
        except (OSError, RuntimeError) as exc:
            return {"ok": False, "error": "hand_interface_error", "detail": str(exc),
                    "outcome_unknown": True}
    original = _NAMES.get(name)
    if original is None:
        return {"ok": False, "error": "unknown_tool", "dispatched": False}
    return await _hand_mcp.dispatch_tool(controller, original, arguments)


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
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(
            data, ensure_ascii=False, allow_nan=False, separators=(",", ":")))],
            isError=not bool(data.get("ok")))

    return Server("inspire-dfq", version="0.1.0", instructions=INSTRUCTIONS,
                  get_tool_input_schema=lambda name: TOOLS.get(name, {}).get("inputSchema"),
                  on_list_tools=list_tools, on_call_tool=call_tool)


async def serve(controller):
    # Keep the same cancellation/receipt-draining shutdown as the original
    # adapter, but expose only this server's independently named tools.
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
        if controller is not None:
            with anyio.CancelScope(shield=True):
                await asyncio.to_thread(controller.close)
        for sig in (signal.SIGTERM, signal.SIGINT):
            loop.remove_signal_handler(sig)


def parser():
    result = argparse.ArgumentParser(description="Independent RH56DFQ MCP/CLI; read-only by default.")
    result.add_argument("--left-port", help="Explicit left serial port; verify wiring, prefer a stable by-id/by-path.")
    result.add_argument("--right-port", help="Explicit right port; must be a different real serial device.")
    result.add_argument("--left-id", type=int, default=1)
    result.add_argument("--right-id", type=int, default=1)
    result.add_argument("--actuate", action="store_true", help="Explicitly allow finger writes; startup sends no motion.")
    result.add_argument("--state-dir", help="DFQ-only persistent receipt directory; separate from the old hand interface.")
    result.add_argument("--force-limit", type=int, default=100, help="Raw protocol cap, not newtons (default 100).")
    result.add_argument("--finger-force", type=int, metavar="RAW",
                        help="Closing force threshold for each axis of both hands (1..1000). "
                             "If omitted, --force-limit applies.")
    result.add_argument("--speed-limit", type=int, default=100, help="Raw protocol cap, not radians/second (default 100).")
    action = result.add_mutually_exclusive_group()
    action.add_argument("--status", action="store_true", help="Print read-only JSON state and exit.")
    action.add_argument("--move", choices=("left", "right"), help="Send a target and return its device write receipt.")
    action.add_argument("--stop", choices=("left", "right", "both"), help="Cancel and request measured-position hold, then exit.")
    action.add_argument("--query", metavar="ID", help="Print an existing DFQ receipt and exit; never resend.")
    target = result.add_mutually_exclusive_group()
    target.add_argument("--angles", nargs=6, type=int, metavar="RAW", help="Six target integers, each 0..1000, for --move.")
    target.add_argument("--finger", choices=_FINGERS, help="Axis for --move or --stop left/right. An index move may first move the thumb for clearance.")
    result.add_argument("--angle", type=int, metavar="RAW", help="One target integer, 0..1000; required with --move --finger, forbidden for --stop.")
    result.add_argument("--request-id", help="Unique ID for --move/--stop; query it after an unknown result.")
    result.add_argument("--reason", help="Reason for --move/--stop.")
    result.add_argument("--duration-s", type=float, help="Seconds to allow each prerequisite thumb movement on an index detour (0.5..15, default 2).")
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
    elif args.query is not None:
        operation, request = "query", {"request_id": args.query}
    options = {name: getattr(args, name) for name in (
        "left_port", "right_port", "left_id", "right_id", "actuate", "state_dir",
        "force_limit", "finger_force", "speed_limit")}
    from .inspire_dfq_control import InspireDFQController
    try:
        controller = InspireDFQController(**options)
    except BlockingIOError:
        # Publish the port-ownership diagnostic through MCP without acquiring another lease.
        controller = None
    except (ValueError, OSError, RuntimeError) as exc:
        print("inspire-dfq: " + str(exc), file=sys.stderr)
        return 2
    if operation:
        try:
            data = asyncio.run(dispatch_tool(controller, "inspire_dfq_" + operation, request))
            print(json.dumps(data, ensure_ascii=False, allow_nan=False))
            return 0 if data.get("ok") else 1
        finally:
            if controller is not None:
                controller.close()
    try:
        asyncio.run(serve(controller))
    except (asyncio.CancelledError, KeyboardInterrupt):
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
