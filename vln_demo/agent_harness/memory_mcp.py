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


_memory: MemoryStore | None = None
_BUDGET = "本工具调用占本轮获取信息批次；程序自动归档不占批次。只读取当前任务原文，不进行语义搜索或额外模型总结。已有信息足够就直接决策，不为用满预算读取历史。"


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
        Tool(name="memory_overview", description="读取当前任务记忆计数、轮次范围和最近20条元数据，不返回内容摘要。每轮输入已有目录；只有需要更新时调用，已知记录/图片编号直接读取。" + _BUDGET,
             inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="memory_list", description="所需编号未知时，按相关类别、轮次、来源或image_id分页列出当前任务原文记录。kind=image_annotation可列图片公开总结版本；latest_only=true仅列各图片当前有效总结，未指定image_id时列当前任务所有图片的最新总结。已有编号无需先列目录。" + _BUDGET,
             inputSchema={"type": "object", "properties": {"kind": {"type": "string"}, "cycle": integer,
                          "source": {"type": "string"}, "offset": integer,
                          "image_id": {"type": "string"}, "latest_only": {"type": "boolean"},
                          "limit": {"type": "integer", "minimum": 1, "maximum": 100}}, "additionalProperties": False}),
        Tool(name="memory_read", description="按record_id和字符偏移分页读取原文；用offset/limit只选择判断所需的原文字页，库内原文不截断。reference_description是任务参考图的详细说明，image_annotation是某次模型看图后的公开标签/总结，二者均为模型生成且独立于原图；图片保留image_id引用，确需看图时用memory_read_image取回。" + _BUDGET,
             inputSchema={"type": "object", "properties": {"record_id": {"type": "string"}, "offset": integer,
                          "limit": {"type": "integer", "minimum": 1, "maximum": 16000}},
                          "required": ["record_id"], "additionalProperties": False}),
        Tool(name="memory_read_image", description="按当前任务image_id返回已归档的原始图片及来源/轮次/批次/调用编号，并附latest_annotation的标签/记录编号/版本短索引，不自动展开总结全文。role=task_reference表示用户提供的任务参考图，不是实时传感器观测，导入时间不代表拍摄时间。" + _BUDGET,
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


server = Server("vln-task-memory", on_list_tools=list_tools, on_call_tool=call_tool)


async def main():
    try:
        _store()
        async with stdio_server() as (read_stream, write_stream):
            await server.run(read_stream, write_stream, server.create_initialization_options())
    finally:
        if _memory is not None:
            _memory.close()


if __name__ == "__main__":
    asyncio.run(main())
