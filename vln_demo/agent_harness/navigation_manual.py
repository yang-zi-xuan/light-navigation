"""Read the single model-facing navigation manual and its tool table.

Tool schemas and live task data remain code-owned. Static descriptions are
selected from this document so MCP, compatibility clients and handoffs agree.
"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path
import re


MANUAL_PATH = Path(__file__).with_name("navigation_instructions.md")
_TOOL_SECTIONS = {"原生工具", "兼容入口", "记忆与归档"}


def read_manual() -> str:
    return MANUAL_PATH.read_text(encoding="utf-8")


@lru_cache(maxsize=8)
def _sections(text: str) -> dict[str, str]:
    matches = list(re.finditer(r"^## ([^\n]+)\n", text, re.MULTILINE))
    result = {}
    for index, match in enumerate(matches):
        title = match[1].strip()
        if title in result:
            raise ValueError("Duplicate navigation manual section: " + title)
        end = matches[index + 1].start() if index + 1 < len(matches) else len(text)
        result[title] = text[match.end():end].strip()
    return result


def section(title: str) -> str:
    """Select a static protocol or compatibility reference without another file."""
    return _sections(read_manual())[title]


@lru_cache(maxsize=8)
def _tool_descriptions(text: str) -> dict[str, str]:
    descriptions = {}
    for title, body in _sections(text).items():
        if title not in _TOOL_SECTIONS:
            continue
        for line in body.splitlines():
            if not line.startswith("|"):
                continue
            columns = line.strip().strip("|").split("|")
            if len(columns) != 2:
                continue
            names = re.findall(r"`([a-z][a-z0-9_]*)`", columns[0])
            description = columns[1].strip()
            if not description:
                continue
            for name in names:
                if name in descriptions:
                    raise ValueError("Duplicate navigation tool description: " + name)
                descriptions[name] = description
    return descriptions


def tool_description(name: str) -> str:
    return _tool_descriptions(read_manual())[name]
