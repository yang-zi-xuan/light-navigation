"""Native stdio MCP for Codex. No API key or Agents SDK is required."""
from __future__ import annotations

import asyncio
import json
import os
from pathlib import Path
import signal
import sys

import anyio
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ImageContent, ListToolsResult, TextContent, Tool, ToolAnnotations

from .codex_runtime import RobotRuntime
from .codex_tools import TOOLS
from .model_projection import compact_codex_result
from .navigation_manual import read_manual


# CODEX.md links to this packaged source; MCP and handoff use identical instructions.
INSTRUCTIONS = read_manual()

def create_server(runtime):
    async def list_tools(ctx, params):
        client = ctx.session.client_params
        is_claude_code = client is not None and client.client_info.name == "claude-code"
        tools = []
        for name, definition in (getattr(runtime, "tools", None) or TOOLS).items():
            schema = definition["inputSchema"]
            if is_claude_code and "oneOf" in schema:
                # Claude drops tools with a top-level oneOf. Keep the original
                # schema for server-side validation, including coordinate pairs.
                schema = {key: value for key, value in schema.items() if key != "oneOf"}
            tools.append(Tool(
                name=name, description=definition["description"], inputSchema=schema,
                annotations=ToolAnnotations(readOnlyHint=definition["read_only"],
                                            destructiveHint=not definition["read_only"],
                                            idempotentHint=definition["read_only"], openWorldHint=False)))
        return ListToolsResult(tools=tools)

    async def call_tool(ctx, params):
        data, images = await runtime.call(params.name, params.arguments or {})
        model_data = compact_codex_result(params.name, data)
        content = [TextContent(type="text", text=json.dumps(model_data, ensure_ascii=False, allow_nan=False, separators=(",", ":")))]
        content.extend(ImageContent(type="image", data=frame["data"], mimeType=frame["mime_type"])
                       for frame in images)
        return CallToolResult(content=content, isError=not bool(data.get("ok")))

    return Server("longan-robot", version="1.0.0", instructions=INSTRUCTIONS,
                  get_tool_input_schema=lambda name: (getattr(runtime, "tools", None) or TOOLS).get(name, {}).get("inputSchema"),
                  on_list_tools=list_tools, on_call_tool=call_tool)


async def serve():
    loop = asyncio.get_running_loop()
    task = asyncio.current_task()
    stopping = False

    def request_shutdown():
        nonlocal stopping
        if not stopping:
            stopping = True
            task.cancel()

    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, request_shutdown)
    runtime = RobotRuntime(os.getenv("VLN_MOTION_BACKEND", "lidar"),
                           task_id=os.getenv("LONGAN_NAVIGATION_TASK_ID"))
    server = create_server(runtime)
    # MCP's generic AsyncFile reader waits in a non-cancellable readline worker.
    # A pipe that stays open after SIGTERM would delay owner cancellation forever.
    # asyncio's pipe reader is cancellable and needs no per-read worker thread.
    reader = asyncio.StreamReader(limit=2 ** 20)
    pipe = os.fdopen(os.dup(sys.stdin.fileno()), "rb", buffering=0)
    pipe_transport, _ = await loop.connect_read_pipe(lambda: asyncio.StreamReaderProtocol(reader), pipe)

    class Input:
        def __aiter__(self):
            return self

        async def __anext__(self):
            line = await reader.readline()
            if not line:
                raise StopAsyncIteration
            return line.decode("utf-8", errors="replace")

    try:
        async with stdio_server(stdin=Input()) as (read_stream, write_stream):
            await server.run(read_stream, write_stream, server.create_initialization_options())
    finally:
        stopping = True
        pipe_transport.close()
        with anyio.CancelScope(shield=True):
            await runtime.close()
        for sig in (signal.SIGTERM, signal.SIGINT):
            loop.remove_signal_handler(sig)


def main():
    try:
        asyncio.run(serve())
    except (asyncio.CancelledError, KeyboardInterrupt):
        pass


if __name__ == "__main__":
    main()
