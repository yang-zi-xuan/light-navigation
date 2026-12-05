"""Read-only MCP access to navigation tasks, event logs and recorded images."""
from __future__ import annotations

import asyncio
import base64
import json
import os
from pathlib import Path
import sqlite3

from jsonschema import Draft202012Validator, ValidationError
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ImageContent, ListToolsResult, TextContent, Tool, ToolAnnotations

from .archive_reader import archived_tasks, find_task
from .memory_store import MemoryStore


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


def _image_result(store, image_id):
    image = store.get_image(image_id)
    return _result({"ok": True, **image[0]}, image=image)


def _archive_tool(description, properties, handler, required=()):
    return {
        "description": description,
        "handler": handler,
        "inputSchema": {
            "type": "object", "properties": {"task_id": _TASK_SELECTOR, **properties}, "required": list(required),
            "additionalProperties": False,
        },
    }


_STRING = {"type": "string"}
_INDEX = {"type": "integer", "minimum": 0}
_PAGE_LIMIT = {"type": "integer", "minimum": 1, "maximum": 100}
_TASK_SELECTOR = {"type": "string", "minLength": 1, "maxLength": 4096,
                  "description": "任务 ID，或 archive_overview 返回的原始目录名。"}
TOOLS = {
    "archive_overview": _archive_tool(
        "列出归档任务，或指定 task_id 读取该任务的最近记录和计数。使用 offset 和 limit 分页。",
        {"offset": _INDEX, "limit": _PAGE_LIMIT},
        lambda store, **arguments: _result({"ok": True, **store.overview(**arguments)}),
    ),
    "archive_list": _archive_tool(
        "按 `kind/cycle/source/image_id` 分页列编号。日志可用 `kind=journal` 或 "
        "`source=codex/lightnav/ros_bridge` 中的单一来源筛选。`latest_only` 仅列最新图片总结。",
        {"kind": _STRING, "cycle": _INDEX, "source": _STRING, "offset": _INDEX,
         "image_id": _STRING, "latest_only": {"type": "boolean"},
         "limit": _PAGE_LIMIT},
        lambda store, **arguments: _result({"ok": True, **store.list_records(**arguments)}),
    ),
    "archive_read": _archive_tool(
        "`record_id,offset,limit` 按字符分页读相关原文，单页 ≤16000 字符，`next_offset` 表示后页。",
        {"record_id": _STRING, "offset": _INDEX,
         "limit": {"type": "integer", "minimum": 1, "maximum": 16000}},
        lambda store, **arguments: _result({"ok": True, **store.read_text(**arguments)}),
        ["record_id"],
    ),
    "archive_read_image": _archive_tool(
        "用 `image_id` 读取归档图片及来源和时间。旧版图片总结索引在 `latest_annotation` 中。",
        {"image_id": _STRING},
        _image_result,
        ["image_id"],
    ),
}


async def list_tools(ctx, params) -> ListToolsResult:
    return ListToolsResult(tools=[
        Tool(name=name, description=definition["description"], inputSchema=definition["inputSchema"],
             annotations=ToolAnnotations(readOnlyHint=True, destructiveHint=False, openWorldHint=False))
        for name, definition in TOOLS.items()
    ])


async def call_tool(ctx, params) -> CallToolResult:
    arguments = {} if params.arguments is None else params.arguments
    definition = TOOLS.get(params.name)
    if definition is None:
        return _result({"ok": False, "error": "unknown_tool"}, error=True)
    try:
        Draft202012Validator(definition["inputSchema"]).validate(arguments)
        options = dict(arguments)
        task_id = options.pop("task_id", None)
        pinned_task = os.getenv("VLN_MEMORY_TASK_ID")
        if pinned_task:
            if task_id not in (None, pinned_task):
                raise ValueError("task does not match the configured archive")
            return definition["handler"](_store(), **options)
        tasks = archived_tasks()
        if task_id is None and params.name == "archive_overview":
            offset = options.get("offset", 0)
            end = offset + options.get("limit", 100)
            return _result({"ok": True, "tasks": [task.describe() for task in tasks[offset:end]],
                            "next_offset": end if end < len(tasks) else None})
        if task_id is None:
            return _result({"ok": False, "error": "task_id_required"}, error=True)
        with find_task(tasks, task_id).open() as store:
            return definition["handler"](store, **options)
    except ValidationError:
        return _result({"ok": False, "error": "invalid arguments"}, error=True)
    except KeyError:
        return _result({"ok": False, "error": "record or image not found in current task"}, error=True)
    except (ValueError, TypeError, PermissionError):
        return _result({"ok": False, "error": "invalid current-task memory request or configuration"}, error=True)
    except (OSError, sqlite3.Error):
        return _result({"ok": False, "error": "current-task memory unavailable"}, error=True)


server = Server(
    "astra-task-archive",
    instructions="只读查询任务归档。先用 archive_overview 找到任务，再用 archive_list 查询记录和图片编号。",
    get_tool_input_schema=lambda name: TOOLS.get(name, {}).get("inputSchema"),
    on_list_tools=list_tools,
    on_call_tool=call_tool,
)


async def serve():
    try:
        if os.getenv("VLN_MEMORY_TASK_ID"):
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
