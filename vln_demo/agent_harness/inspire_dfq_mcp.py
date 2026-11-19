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


INSTRUCTIONS = """因时 RH56DFQ 独立手指接口，不导入机器人运行时、不接管手臂或本体。
默认只读；动作必须由启动参数显式启用 --actuate。未配置端口时 state 只列设备。
串口编号不证明左右，需核实实际接线；左右必须是不同真实串口，ID 也需明确。
angles 顺序为小指、无名指、中指、食指、拇指弯曲、拇指旋转，数值是 0–1000
原始协议整数而非弧度；一次每轴相对实测最多变化 1000。
move_axis 检查指定手指的状态、错误及温度。速度设定超过上限时先调低对应轴的速度并回读，再写角度。单轴食指请求会检查整段自身碰撞路径。
食指张开受阻时，可先让开拇指并确认实测姿态，再执行食指动作。回执给出 planned_steps，
找不到路径时返回 index_path_blocked。其余单轴动作只更新指定的角度目标；
其余轴已有电流保护仍保留。指定手指状态5仍拒绝动作，不绕过设备保护。
move 一次更新六轴目标，duration_s 是每次写入后的到位确认期限，默认 2 秒。
到期仍未到位时保存 status=expired、reached=false 的回执，本次动作结束，不补发保持指令或重试。
新请求可更新对应轴的目标。设备可能继续执行最后写入的目标。需要保持当前位置时显式调用 stop。
原始状态 255 表示状态信息不可用，不能据此宣称运动、停止、到位或固件版本匹配。
确认到位须回读目标和连续三个稳定的实测位置。
控制器检查报告的保护状态、故障、电流和温度。写入 ACK 只确认设备接收。
同手等待到位时，新的有效移动请求可替换旧动作，旧回执记为 status=superseded。
每个新动作使用唯一 request_id。重复提交相同请求只返回原回执。客户端丢失回复或写入结果未知时，用原 ID 查询回执。
state 的 unresolved_request_ids 列出待核对的回执。已写入的单轴保持目标确认超时时，下一条动作先核对目标寄存器和稳定反馈。若仍有未决写入，按返回的 ID 查询原始回执。
stop 取消等待，并尝试以当前实测位置保持；须检查 physical_hold_confirmed，
软件取消不等于实体已停止，也不是卸力、硬件急停或本体停止。
stop 可在 side=left/right 时指定 finger，只保持该指；省略 finger 保留原整手停止行为。
端口仅供一个手部进程使用，不为此接口启动或重启机器人本体/手臂控制。
本接口使用独立持久回执目录，写历史绑定端口和 ID；不要删除历史来重放请求。
退出等待在途请求入库并关闭串口，不追加动作；手可能继续最后目标并保持受力。
"""

_NAMES = {"inspire_dfq_" + operation: "inspire_hand_" + operation
          for operation in ("state", "move", "stop", "query")}
_DESCRIPTIONS = {
    "state": "只读检查 RH56DFQ 实测角度、错误、温度及原始电流/力反馈。状态255按不可用显示，不猜运动状态或固件版本。side默认both；无端口时只列设备，串口编号不能证明左右。",
    "move": "给单只 RH56DFQ 发送一次六轴目标，再等实测位置确认。angles 为 0–1000 整数，依次为小指、无名指、中指、食指、拇指弯曲、拇指旋转。每轴相对实测最多变化 1000。duration_s 默认 2 秒。到位回执为 reached=true。到期未到位时返回 status=expired，可下发新目标。工具不补发保持指令。需显式 --actuate。固件保护、错误和温度检查仍启用。状态 255 不可用。写入结果未知时查询原 request_id。",
    "stop": "取消 RH56DFQ 当前等待，再尝试保持实测位置。side默认both；可在side为left/right时指定finger，只保持该指，其余角度目标不变。省略finger保留整手停止。需显式--actuate；固件保护、错误和温度检查仍启用。检查physical_hold_confirmed 确认保持结果。",
    "query": "用原 request_id 只读查询动作回执，包括到位、到期、被新请求替换及写入结果未知的记录。",
}
TOOLS = {}
for _name, _old_name in _NAMES.items():
    _definition = copy.deepcopy(_hand_mcp.TOOLS[_old_name])
    _definition["description"] = _DESCRIPTIONS[_name.removeprefix("inspire_dfq_")]
    TOOLS[_name] = _definition
TOOLS["inspire_dfq_move"]["inputSchema"]["properties"]["duration_s"]["default"] = 2.0
_FINGERS = ("pinky", "ring", "middle", "index", "thumb_bend", "thumb_rotation")
_stop_schema = TOOLS["inspire_dfq_stop"]["inputSchema"]
_stop_schema["properties"]["finger"] = {"type": "string", "enum": list(_FINGERS)}
_stop_schema["allOf"] = [{"if": {"required": ["finger"]}, "then": {
    "required": ["side"], "properties": {"side": {"enum": ["left", "right"]}}}}]
_STOP_VALIDATOR = Draft202012Validator(_stop_schema)
_move_properties = TOOLS["inspire_dfq_move"]["inputSchema"]["properties"]
TOOLS["inspire_dfq_move_axis"] = {
    "description": "控制单只 RH56DFQ 的一个轴。finger=index 时检查食指自身碰撞路径，张开受阻时可能先移动拇指。其他 finger 只更新所选轴。finger 为 pinky/ring/middle/index/thumb_bend/thumb_rotation，angle 为 0–1000 整数。被移动轴处于保护时拒绝动作。需显式 --actuate。duration_s 是每段写入后的到位确认期限，默认 2 秒。某段到期未到位时返回 status=expired，剩余计划结束，可下发新目标。回执列出 planned_steps、completed_steps 和 reached。写入结果未知时查询原 request_id。",
    "read_only": False,
    "inputSchema": {
        "type": "object",
        "properties": {
            **{key: copy.deepcopy(_move_properties[key])
               for key in ("request_id", "reason", "side", "duration_s")},
            "finger": {"type": "string", "enum": list(_FINGERS)},
            "angle": copy.deepcopy(_move_properties["angles"]["items"]),
        },
        "required": ["request_id", "reason", "side", "finger", "angle"],
        "additionalProperties": False,
    },
}
_AXIS_VALIDATOR = Draft202012Validator(TOOLS["inspire_dfq_move_axis"]["inputSchema"])


async def dispatch_tool(controller, name, arguments):
    """Reuse the existing schema/type validation without changing its globals."""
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
    action.add_argument("--move", choices=("left", "right"), help="Send one target and wait for confirmation, then exit.")
    action.add_argument("--stop", choices=("left", "right", "both"), help="Cancel and request measured-position hold, then exit.")
    action.add_argument("--query", metavar="ID", help="Print an existing DFQ receipt and exit; never resend.")
    target = result.add_mutually_exclusive_group()
    target.add_argument("--angles", nargs=6, type=int, metavar="RAW", help="Six target integers, each 0..1000, for --move.")
    target.add_argument("--finger", choices=_FINGERS, help="Single finger for --move or --stop left/right; other angle targets are unchanged.")
    result.add_argument("--angle", type=int, metavar="RAW", help="One target integer, 0..1000; required with --move --finger, forbidden for --stop.")
    result.add_argument("--request-id", help="Unique ID for --move/--stop; query it after an unknown result.")
    result.add_argument("--reason", help="Reason for --move/--stop.")
    result.add_argument("--duration-s", type=float, help="Move confirmation timeout, 0.5..15 seconds (default 2).")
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
    except (ValueError, OSError, RuntimeError) as exc:
        print("inspire-dfq: " + str(exc), file=sys.stderr)
        return 2
    if operation:
        try:
            data = asyncio.run(dispatch_tool(controller, "inspire_dfq_" + operation, request))
            print(json.dumps(data, ensure_ascii=False, allow_nan=False))
            return 0 if data.get("ok") else 1
        finally:
            controller.close()
    try:
        asyncio.run(serve(controller))
    except (asyncio.CancelledError, KeyboardInterrupt):
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
