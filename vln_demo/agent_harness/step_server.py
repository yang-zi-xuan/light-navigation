from __future__ import annotations
import asyncio
import json
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ListToolsResult, TextContent, Tool
from .vln_stick import STEP_DURATION_MIN_S, STEP_DURATION_MAX_S, bridge_request
from .navigation_manual import read_manual
from .legacy_api_contract import tool_description


def _result(payload: dict, error: bool = False) -> CallToolResult:
    return CallToolResult(
        content=[TextContent(type="text", text=json.dumps(payload, separators=(",", ":"), ensure_ascii=False))],
        isError=error,
    )


async def list_tools(ctx, params) -> ListToolsResult:
    return ListToolsResult(tools=[
        Tool(
            name="step",
            description=tool_description("step"),
            inputSchema={
                "type": "object",
                "properties": {
                    "lx": {"type": "number"},
                    "ly": {"type": "number"},
                    "rx": {"type": "number"},
                    "duration_s": {"type": "number", "minimum": STEP_DURATION_MIN_S, "maximum": STEP_DURATION_MAX_S},
                    "reason": {"type": "string"},
                },
                "required": ["lx", "ly", "rx", "duration_s", "reason"],
                "additionalProperties": False,
            },
        ),
        Tool(
            name="finish_navigation",
            description=tool_description("finish_navigation"),
            inputSchema={
                "type": "object",
                "properties": {
                    "status": {"type": "string", "enum": ["arrived", "stopped"]},
                    "reason": {"type": "string"},
                },
                "required": ["status", "reason"],
                "additionalProperties": False,
            },
        ),
        Tool(
            name="answer_user",
            description=tool_description("answer_user"),
            inputSchema={
                "type": "object",
                "properties": {"answer": {"type": "string", "minLength": 1}},
                "required": ["answer"],
                "additionalProperties": False,
            },
        ),
    ])


async def call_tool(ctx, params) -> CallToolResult:
    if params.name == "answer_user":
        arguments = params.arguments
        if (not isinstance(arguments, dict) or set(arguments) != {"answer"}
                or not isinstance(arguments.get("answer"), str) or not arguments["answer"].strip()):
            return _result({"ok": False, "answered": False, "error": "invalid_answer_arguments"}, error=True)
        return _result({"ok": True, "answered": True, "answer": arguments["answer"]})
    if params.name == "finish_navigation":
        arguments = params.arguments
        if (not isinstance(arguments, dict) or set(arguments) != {"status", "reason"}
                or arguments.get("status") not in ("arrived", "stopped")
                or not isinstance(arguments.get("reason"), str) or not arguments["reason"].strip()):
            return _result({"ok": False, "finished": False, "error": "invalid_finish_arguments"}, error=True)
        return _result({"ok": True, "finished": True,
                        "status": arguments["status"], "reason": arguments["reason"]})
    if params.name != "step":
        return _result({"ok": False, "accepted": False, "error": "unknown tool"}, error=True)
    arguments = params.arguments or {}
    response = bridge_request({
        "op": "step",
        "lx": arguments.get("lx"),
        "ly": arguments.get("ly"),
        "rx": arguments.get("rx"),
        "duration_s": arguments.get("duration_s"),
    })
    return _result(response, error=not bool(response.get("ok")))


server = Server("vln-step", instructions=read_manual(), on_list_tools=list_tools, on_call_tool=call_tool)


async def main():
    async with stdio_server() as (read_stream, write_stream):
        await server.run(read_stream, write_stream, server.create_initialization_options())


if __name__ == "__main__":
    asyncio.run(main())
