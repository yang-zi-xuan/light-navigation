"""Native stdio MCP for Codex. No API key or Agents SDK is required."""
from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import json
import os
import signal
import sys

import anyio
from mcp.server import Server
from mcp.server.lowlevel.server import NotificationOptions
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ImageContent, ListToolsResult, TextContent, Tool, ToolAnnotations

from .codex_runtime import RobotRuntime
from .codex_tools import TOOLS
from .model_projection import compact_codex_result
from .navigation_manual import read_manual


# Also imported by manual consumers outside the stdio server.
INSTRUCTIONS = read_manual()


def create_server(runtime):
    session = None
    advertised_controller = None
    instructions_controller = runtime.controller

    async def watch_tools():
        nonlocal advertised_controller
        while True:
            await anyio.sleep(1)
            if session is None:
                continue
            runtime.refresh_controller()
            if runtime.controller != advertised_controller:
                advertised_controller = runtime.controller
                try:
                    await session.send_tool_list_changed()
                except (anyio.BrokenResourceError, anyio.ClosedResourceError):
                    return

    @asynccontextmanager
    async def lifespan(server):
        async with anyio.create_task_group() as group:
            if runtime.follow_controller:
                group.start_soon(watch_tools)
            try:
                yield
            finally:
                group.cancel_scope.cancel()

    async def list_tools(ctx, params):
        nonlocal session, advertised_controller
        runtime.refresh_controller()
        session = ctx.session
        advertised_controller = runtime.controller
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
        nonlocal instructions_controller
        data, images = await runtime.call(params.name, params.arguments or {})
        model_data = compact_codex_result(params.name, data)
        # MCP initialize is sent once. A tools/list_changed notification alone
        # cannot replace the previous controller's walking and arm instructions.
        if instructions_controller != runtime.controller:
            current = runtime.controller
            model_data["controller_transition"] = {
                "previous": instructions_controller, "current": current,
                "instructions": read_manual(controller=current)}
            instructions_controller = current
        content = [TextContent(type="text", text=json.dumps(model_data, ensure_ascii=False, allow_nan=False, separators=(",", ":")))]
        content.extend(ImageContent(type="image", data=frame["data"], mimeType=frame["mime_type"])
                       for frame in images)
        return CallToolResult(content=content, isError=not bool(data.get("ok")))

    return Server("longan-robot", version="1.0.0", instructions=read_manual(controller=runtime.controller)
                  + "\n会话中运控切换后，按最新工具清单和工具回执 controller_transition.instructions 中的说明操作。",
                  lifespan=lifespan,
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
    # The usual launcher can connect to an existing outlet before a valid
    # lifecycle record is visible. Discover its profile before initialize.
    if runtime.follow_controller and runtime.selection_key[0] == "default":
        runtime.refresh_controller(await runtime.state())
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
            await server.run(read_stream, write_stream, server.create_initialization_options(
                notification_options=NotificationOptions(tools_changed=runtime.follow_controller)))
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
