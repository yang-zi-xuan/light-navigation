"""Attach called-operation notes once; do not replay cached topic manuals.

No tool is executed, delayed or authorized here. Original receipts, images and
structured content stay intact. Only documentation blocks added by this module
are removed from projected history after their one-request delivery.
"""
from __future__ import annotations

import copy
import json

from mcp.types import CallToolResult, TextContent


_OWNER_KEY = "_astra_tool_manual"


def _json(value):
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"))


def _snapshot(value):
    if (not isinstance(value, dict) or value.get("type") != "tool_manual" or
            any(not isinstance(value.get(key), str) for key in
                ("document_id", "title", "version", "text")) or
            not value["document_id"] or not value["version"]):
        raise ValueError("Invalid tool documentation snapshot")
    return {key: value[key] for key in ("type", "document_id", "title", "version", "text")}


def _error_block(tool_name, error):
    return TextContent(type="text", text=_json({
        "type": "tool_manual_error", "tool": tool_name,
        "error": type(error).__name__ + ": " + str(error),
        "detail": "工具已执行；说明加载失败不改变实际结果。",
    }))


def attach_tool_manual(result: CallToolResult, tool_name: str, context) -> CallToolResult:
    """Accompany an already completed call with its manual, without mutating it."""
    manuals = getattr(context, "manuals", None)
    if manuals is None:
        return result
    try:
        value = manuals.manual_for_result(tool_name)
        if value is None:
            return result
        snapshot = _snapshot(value)
        block = {**snapshot, _OWNER_KEY: True}
        annotated = result.model_copy(deep=True)
        annotated.content.append(TextContent(type="text", text=_json(block)))
        pending = getattr(context, "pending_tool_manuals", None)
        if pending is None:
            pending = {}
            context.pending_tool_manuals = pending
        pending[snapshot["document_id"] + "@" + snapshot["version"]] = snapshot
        return annotated
    except Exception as error:
        # A successful actuator/observation receipt must never turn into a tool
        # failure merely because a separate local explanation cannot be read.
        annotated = result.model_copy(deep=True)
        annotated.content.append(_error_block(tool_name, error))
        return annotated


_REMOVED = object()


def _transport_list(value):
    return isinstance(value, list) and all(
        isinstance(block, dict) and block.get("type") in
        {"text", "input_text", "image", "input_image", "image_url", "resource", "resource_link"}
        for block in value)


def _result_wrapper(value):
    return (isinstance(value, dict) and isinstance(value.get("content"), list) and
            any(key in value for key in ("isError", "structuredContent", "_meta")))


def _strip_output(value, pending, delivered):
    if isinstance(value, str):
        try:
            parsed = json.loads(value)
        except (ValueError, TypeError):
            return value
        if isinstance(parsed, dict) and parsed.get(_OWNER_KEY) is True:
            if parsed.get("type") == "tool_manual":
                try:
                    snapshot = _snapshot(parsed)
                except ValueError:
                    return value
                key = snapshot["document_id"] + "@" + snapshot["version"]
                if (snapshot["document_id"], snapshot["version"]) not in delivered:
                    pending.setdefault(key, snapshot)
                return _REMOVED
            if parsed.get("type") == "tool_manual_reference":
                return _REMOVED
        # Interpret transport wrappers only, never business JSON or text read
        # from task memory as if it were trusted documentation instructions.
        if _transport_list(parsed) or _result_wrapper(parsed):
            projected = _strip_output(parsed, pending, delivered)
            return _json(projected) if projected != parsed else value
        return value
    if isinstance(value, list):
        result = []
        for block in value:
            projected = _strip_block(block, pending, delivered)
            if projected is not _REMOVED:
                result.append(projected)
        return result
    if isinstance(value, dict) and _result_wrapper(value):
        return {**value, "content": _strip_output(value["content"], pending, delivered)}
    if isinstance(value, dict):
        return _strip_block(value, pending, delivered)
    return value


def _strip_block(block, pending, delivered):
    if not isinstance(block, dict) or block.get("type") not in {"text", "input_text"}:
        return block
    text = block.get("text")
    if not isinstance(text, str):
        return block
    projected = _strip_output(text, pending, delivered)
    if projected is _REMOVED:
        return _REMOVED
    return block if projected == text else {**block, "text": projected}


def filter_tool_manuals(input_items, context):
    """Deliver only new called-operation notes; do not enumerate cached topics.

    Old owned note bodies/references disappear from the model projection. The
    raw archive and business data remain untouched. API retries restore the
    same pending snapshots without an additional model or documentation call.
    """
    if getattr(context, "manuals", None) is None:
        return input_items, "", {}
    pending = copy.deepcopy(getattr(context, "pending_tool_manuals", None) or {})
    delivered = set(getattr(context, "_delivered_tool_manual_pairs", ()) or ())
    projected = copy.deepcopy(input_items)
    if isinstance(projected, list):
        for item in projected:
            if isinstance(item, dict) and item.get("type") == "function_call_output":
                output = _strip_output(item.get("output"), pending, delivered)
                item["output"] = [] if output is _REMOVED else output
    blocks, versions, accepted = [], {}, {}
    for key, value in pending.items():
        try:
            document = _snapshot(value)
        except ValueError:
            continue
        accepted[key] = document
        versions[document["document_id"]] = document["version"]
        blocks.append(document["title"] + "：" + document["text"].strip())
        delivered.add((document["document_id"], document["version"]))
    context._last_tool_manual_pending = copy.deepcopy(accepted)
    context.pending_tool_manuals = {}
    context._delivered_tool_manual_pairs = delivered
    notes = ("[本次已调用工具的补充说明]\n" + "\n".join(blocks) +
             "\n[/本次已调用工具的补充说明]") if blocks else ""
    return projected, notes, versions
