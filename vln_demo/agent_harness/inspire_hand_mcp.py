"""Independent stdio MCP for explicitly configured Inspire RH56 hand ports."""
from __future__ import annotations

import argparse
import asyncio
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


INSTRUCTIONS = """因时 RH56 灵巧手独立接口。只控制显式配置的手部串口，不接管机器人本体。
启动默认只读；未配置端口时 inspire_hand_state 仅返回 USB/串口清单，不能据此猜左右。
先用 inspire_hand_state 检查通信、配置和实际角度。角度顺序为小指、无名指、中指、食指、
拇指弯曲、拇指旋转；angles 是 0–1000 的原始协议整数，不是弧度。
move 只允许单手，每次每轴最多变化 200；force_limit/speed_limit 也是原始协议值，不能换算为 N。
所有写操作使用唯一 request_id；超时或结果未知时查询原 ID，不用新 ID 重试。
inspire_hand_stop 取消软件插值，并尝试保持当前实测位置；它不是卸力、硬件急停或本体停止。
move 的 reached 和 stop 的 physical_hold_confirmed 仅在状态全为 2/3、连续两次位置差不超过
5 raw 且距目标不超过 20 raw 时确认；确认窗口 0.75 秒，只补读，不重发角度。
stop 初读发现故障、过温或保护态时拒绝保持写入，software_cancelled 不代表已物理停止。
双手需分别配置不同的真实串口；首版不支持同一串口上的多 ID 总线。
同串口的其他手部桥必须由操作员先停止；TIOCEXCL 不能排除已经打开端口的旧进程。
有写请求历史的 state_dir 绑定端口与 ID，换映射须使用独立目录。关闭进程等待在途回执入库，
只取消软件插值并关闭串口，不追加动作；设备可能继续最后目标并保持受力。
RH56DFQ 的具体硬件和固件版本尚未由本接口识别，不能把协议回包当作版本一致性证明。
"""


def _schema(properties, required=()):
    return {"type": "object", "properties": properties, "required": list(required),
            "additionalProperties": False}


_SIDE = {"type": "string", "enum": ["left", "right", "both"]}
_REQUEST_ID = {"type": "string", "pattern": "^[A-Za-z0-9_-]{1,80}$", "minLength": 1, "maxLength": 80}
_REASON = {"type": "string", "minLength": 1, "maxLength": 500}
TOOLS = {
    "inspire_hand_state": {
        "description": "只读检查因时灵巧手反馈、配置和通信；未配置端口时仅返回 USB/串口清单。side 默认 both；不会自动确定左右手或读取固件版本。",
        "read_only": True,
        "inputSchema": _schema({"side": _SIDE}),
    },
    "inspire_hand_move": {
        "description": "让一只因时手缓慢移至六轴原始角度：小指、无名指、中指、食指、拇指弯曲、拇指旋转。angles 各为 0–1000 整数，每轴相对实测位置最多变化 200；duration_s 默认 2 秒。需显式配置端口并启用 actuate。等待执行结果后返回；reached 还要求六轴状态全为 2/3、连续两次位置差≤5 raw、距目标≤20 raw。超时或中断时用 query 查询原 ID。",
        "read_only": False,
        "inputSchema": _schema({
            "request_id": _REQUEST_ID, "reason": _REASON,
            "side": {"type": "string", "enum": ["left", "right"]},
            "angles": {"type": "array", "minItems": 6, "maxItems": 6,
                       "items": {"type": "integer", "minimum": 0, "maximum": 1000}},
            "duration_s": {"type": "number", "minimum": 0.5, "maximum": 15.0},
        }, ("request_id", "reason", "side", "angles")),
    },
    "inspire_hand_stop": {
        "description": "先取消指定因时手的软件插值，再尝试保持当前实测位置；side 默认 both，需启用 actuate。故障、过温或保护态拒绝保持写入。检查 physical_hold_confirmed；software_cancelled 只说明软件插值取消，不证明手已停。确认要求六轴状态全为 2/3、连续两次位置差≤5 raw、距目标≤20 raw。不是卸力、硬件急停或本体停止。",
        "read_only": False,
        "inputSchema": _schema({"request_id": _REQUEST_ID, "reason": _REASON, "side": _SIDE},
                               ("request_id", "reason")),
    },
    "inspire_hand_query": {
        "description": "只读查询本独立手部接口中 request_id 对应的受理、执行或失败结果；写入结果未知时先查询原 ID。",
        "read_only": True,
        "inputSchema": _schema({"request_id": _REQUEST_ID}, ("request_id",)),
    },
}
_VALIDATORS = {name: Draft202012Validator(tool["inputSchema"]) for name, tool in TOOLS.items()}


async def dispatch_tool(controller, name, arguments):
    """Validate before reaching the controller, including calls outside MCP."""
    if name not in TOOLS:
        return {"ok": False, "error": "unknown_tool", "dispatched": False}
    if not isinstance(arguments, dict):
        return {"ok": False, "error": "invalid_arguments", "dispatched": False}
    error = next(_VALIDATORS[name].iter_errors(arguments), None)
    duration = arguments.get("duration_s", 2.0)
    if error is not None or (name == "inspire_hand_move" and
                            (not isinstance(duration, (int, float)) or not math.isfinite(duration))):
        return {"ok": False, "error": "invalid_arguments", "dispatched": False}
    method = {"inspire_hand_state": controller.state, "inspire_hand_move": controller.move,
              "inspire_hand_stop": controller.stop, "inspire_hand_query": controller.query}[name]
    try:
        return await asyncio.to_thread(method, **arguments)
    except (ValueError, TypeError) as exc:
        return {"ok": False, "error": "invalid_hand_request", "detail": str(exc)}
    except (OSError, RuntimeError) as exc:
        # A write may already have reached the serial device; never label this rejected.
        return {"ok": False, "error": "hand_interface_error", "detail": str(exc),
                "outcome_unknown": not TOOLS[name]["read_only"]}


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

    return Server("inspire-hand", version="0.1.0", instructions=INSTRUCTIONS,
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
    try:
        async with stdio_server(stdin=Input()) as (read_stream, write_stream):
            await server.run(read_stream, write_stream, server.create_initialization_options())
    finally:
        stopping = True
        transport.close()
        with anyio.CancelScope(shield=True):
            await asyncio.to_thread(controller.close)
        for sig in (signal.SIGTERM, signal.SIGINT):
            loop.remove_signal_handler(sig)


def parser():
    result = argparse.ArgumentParser(description="Independent Inspire RH56 hand MCP; read-only by default.")
    result.add_argument("--left-port", help="Explicit left-hand serial port; prefer /dev/serial/by-id or by-path.")
    result.add_argument("--right-port", help="Explicit right-hand serial port; must resolve to another real port.")
    result.add_argument("--left-id", type=int, default=1)
    result.add_argument("--right-id", type=int, default=1)
    result.add_argument("--actuate", action="store_true", help="Allow hand commands; startup sends no motion.")
    result.add_argument("--state-dir", help="Persistent request receipts and port ownership files.")
    result.add_argument("--force-limit", type=int, default=100, help="Raw protocol limit, not newtons (default 100).")
    result.add_argument("--speed-limit", type=int, default=100, help="Raw protocol limit (default 100).")
    result.add_argument("--status", action="store_true", help="Print one read-only JSON state and exit.")
    return result


def main(argv=None):
    args = parser().parse_args(argv)
    from .inspire_hand_control import InspireHandController

    options = vars(args).copy()
    options.pop("status")
    try:
        controller = InspireHandController(**options)
    except (ValueError, OSError, RuntimeError) as exc:
        print("inspire-hand: " + str(exc), file=sys.stderr)
        return 2
    if args.status:
        try:
            data = controller.state()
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
