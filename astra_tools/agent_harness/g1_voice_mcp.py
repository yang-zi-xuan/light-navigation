"""Two stdio MCP tools connected to the G1's local voice service."""
from __future__ import annotations

import argparse
import asyncio
from contextlib import suppress
import os
import signal
import sys

from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ListToolsResult, TextContent, Tool, ToolAnnotations

from .g1_voice_protocol import (
    MAX_MESSAGE_BYTES,
    PLAYBACK_TIMEOUT_S,
    TOOLS,
    default_socket_path,
    dump_json_line,
    load_json_line,
    tool_request,
)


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


def _result(data: dict) -> CallToolResult:
    return CallToolResult(
        content=[TextContent(type="text", text=dump_json_line(data).decode("utf-8").rstrip("\n"))],
        structuredContent=data,
        isError=data.get("ok") is not True,
    )


def create_server(socket_path: str) -> Server:
    async def list_tools(_ctx, _params):
        return ListToolsResult(tools=[
            Tool(
                name=name,
                description=definition["description"],
                inputSchema=definition["inputSchema"],
                annotations=ToolAnnotations(
                    readOnlyHint=False,
                    destructiveHint=False,
                    idempotentHint=definition["idempotent"],
                    openWorldHint=True,
                ),
            )
            for name, definition in TOOLS.items()
        ])

    async def call_tool(_ctx, params):
        try:
            request = tool_request(params.name, {} if params.arguments is None else params.arguments)
        except ValueError as error:
            code = "unknown_tool" if str(error) == "unknown_tool" else "invalid_arguments"
            return _result({"ok": False, "error": code})
        return _result(await request_service(socket_path, request))

    return Server(
        "astra-voice",
        version="1.0.0",
        instructions="voice_listen 返回限时收音的讲话转写。voice_speak 通过 G1 扬声器播报指定文字。",
        get_tool_input_schema=lambda name: TOOLS.get(name, {}).get("inputSchema"),
        on_list_tools=list_tools,
        on_call_tool=call_tool,
    )


async def serve(socket_path: str) -> None:
    server = create_server(socket_path)
    # Keep stdio cancellation cooperative while the host still holds stdin open.
    loop = asyncio.get_running_loop()
    task = asyncio.current_task()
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

    for sig in (signal.SIGTERM, signal.SIGINT):
        loop.add_signal_handler(sig, task.cancel)
    try:
        async with stdio_server(stdin=Input()) as (read_stream, write_stream):
            await server.run(read_stream, write_stream, server.create_initialization_options())
    finally:
        transport.close()
        for sig in (signal.SIGTERM, signal.SIGINT):
            loop.remove_signal_handler(sig)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", default=default_socket_path(), help="G1 voice service Unix socket")
    args = parser.parse_args()
    with suppress(asyncio.CancelledError, KeyboardInterrupt):
        asyncio.run(serve(args.socket))


if __name__ == "__main__":
    main()
