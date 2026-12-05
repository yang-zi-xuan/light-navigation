"""Read-only MCP access to one navigation run's original records."""
from __future__ import annotations

import asyncio
import base64
import json
import os
from pathlib import Path
import sqlite3

from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ImageContent, ListToolsResult, TextContent, Tool

from .memory_store import MemoryStore
from .navigation_manual import read_manual


_memory: MemoryStore | None = None


def _store() -> MemoryStore:
    global _memory
    directory = os.getenv("VLN_MEMORY_DIR")
    task_id = os.getenv("VLN_MEMORY_TASK_ID")
    if not directory or not task_id:
        raise ValueError("current task memory is not configured")
    if _memory is None:
        _memory = MemoryStore.open_readonly(directory, task_id)
    elif _memory.task_id != task_id or _memory.directory != Path(directory).resolve():
        raise ValueError("current task memory identity changed")
    return _memory


def _result(data, *, error=False, image=None) -> CallToolResult:
    content = [TextContent(type="text", text=json.dumps(data, ensure_ascii=False, separators=(",", ":")))]
    if image is not None:
        metadata, payload = image
        content.append(ImageContent(type="image", data=base64.b64encode(payload).decode("ascii"), mimeType=metadata["mime_type"]))
    return CallToolResult(content=content, isError=error)


async def list_tools(ctx, params) -> ListToolsResult:
    integer = {"type": "integer", "minimum": 0}
    return ListToolsResult(tools=[
        Tool(name="memory_overview", description="刷新当前任务计数、轮次范围和最近 20 条记录元数据。",
             inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="memory_list",
             description="按 `kind/cycle/source/image_id` 分页列编号。`limit=1–100`，`latest_only` 仅列最新图片总结。",
             inputSchema={"type": "object", "properties": {"kind": {"type": "string"}, "cycle": integer,
                          "source": {"type": "string"}, "offset": integer,
                          "image_id": {"type": "string"}, "latest_only": {"type": "boolean"},
                          "limit": {"type": "integer", "minimum": 1, "maximum": 100}}, "additionalProperties": False}),
        Tool(name="memory_read",
             description="`record_id,offset,limit` 按字符分页读相关原文，单页 ≤16000 字符，`next_offset` 表示后页。",
             inputSchema={"type": "object", "properties": {"record_id": {"type": "string"}, "offset": integer,
                          "limit": {"type": "integer", "minimum": 1, "maximum": 16000}},
                          "required": ["record_id"], "additionalProperties": False}),
        Tool(name="memory_read_image",
             description="`image_id` 读取归档原图及来源和时间。`latest_annotation` 给出总结索引，原图与模型解读分别保留。",
             inputSchema={"type": "object", "properties": {"image_id": {"type": "string"}},
                          "required": ["image_id"], "additionalProperties": False}),
    ])


async def call_tool(ctx, params) -> CallToolResult:
    arguments = params.arguments or {}
    if not isinstance(arguments, dict):
        return _result({"ok": False, "error": "invalid arguments"}, error=True)
    allowed = {"memory_overview": set(), "memory_list": {"kind", "cycle", "source", "offset", "limit", "image_id", "latest_only"},
               "memory_read": {"record_id", "offset", "limit"}, "memory_read_image": {"image_id"}}
    if params.name not in allowed or set(arguments) - allowed[params.name]:
        return _result({"ok": False, "error": "unknown tool or argument"}, error=True)
    try:
        store = _store()
        if params.name == "memory_overview":
            data = store.overview()
        elif params.name == "memory_list":
            data = store.list_records(**arguments)
        elif params.name == "memory_read":
            data = store.read_text(**arguments)
        else:
            image = store.get_image(arguments["image_id"])
            return _result({"ok": True, **image[0]}, image=image)
        return _result({"ok": True, **data})
    except KeyError:
        return _result({"ok": False, "error": "record or image not found in current task"}, error=True)
    except (ValueError, TypeError, PermissionError):
        return _result({"ok": False, "error": "invalid current-task memory request or configuration"}, error=True)
    except (OSError, sqlite3.Error):
        return _result({"ok": False, "error": "current-task memory unavailable"}, error=True)


server = Server("vln-task-memory", instructions=read_manual(), on_list_tools=list_tools, on_call_tool=call_tool)


async def serve():
    try:
        _store()
        async with stdio_server() as (read_stream, write_stream):
            await server.run(read_stream, write_stream, server.create_initialization_options())
    finally:
        if _memory is not None:
            _memory.close()


def main():
    asyncio.run(serve())


if __name__ == "__main__":
    main()
