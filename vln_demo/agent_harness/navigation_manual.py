"""Read the single model-facing navigation manual and its tool table.

Tool schemas and live task data remain code-owned. Static descriptions are
selected from this document so native MCP and handoffs agree.

Pocket 3 text carries a trailing ``<!--pocket3-->`` tag. When Pocket 3 is
disabled, tagged rows and sections are omitted. With the default Pocket 3
profile, MCP and the CODEX.md handoff use the exact same document.
"""
from __future__ import annotations

from functools import lru_cache
from pathlib import Path
import re


MANUAL_PATH = Path(__file__).with_name("navigation_instructions.md")
_TOOL_SECTIONS = {"原生工具"}
_CAMERA_TAG = re.compile(r"\s*<!--\s*(pocket3)\s*-->\s*$")


def read_manual_source() -> str:
    """The canonical CODEX.md handoff, including Pocket 3's tagged text."""
    return MANUAL_PATH.read_text(encoding="utf-8")


@lru_cache(maxsize=16)
def filter_manual(text: str, camera: str) -> str:
    if camera not in {"pocket3", "none"}:
        raise ValueError("unknown Pocket camera: " + str(camera))
    kept, skipping = [], False
    for line in text.splitlines(keepends=True):
        body = line.rstrip("\n")
        tag = _CAMERA_TAG.search(body)
        if body.startswith("## "):
            skipping = bool(tag) and tag[1] != camera
        if skipping:
            continue
        if tag:
            if tag[1] != camera:
                continue
        kept.append(line)
    return "".join(kept)


def read_manual(camera: str | None = None) -> str:
    """The manual the model receives, for the active (or given) Pocket camera."""
    from .pocket_camera import active_pocket_camera
    return filter_manual(read_manual_source(), camera or active_pocket_camera())


@lru_cache(maxsize=8)
def _sections(text: str) -> dict[str, str]:
    matches = list(re.finditer(r"^## ([^\n]+)\n", text, re.MULTILINE))
    result = {}
    for index, match in enumerate(matches):
        title = _CAMERA_TAG.sub("", match[1]).strip()
        if title in result:
            raise ValueError("Duplicate navigation manual section: " + title)
        end = matches[index + 1].start() if index + 1 < len(matches) else len(text)
        result[title] = text[match.end():end].strip()
    return result


def section(title: str, camera: str | None = None) -> str:
    """Select a section of the current MCP navigation manual."""
    return _sections(read_manual(camera))[title]


@lru_cache(maxsize=8)
def _tool_descriptions(text: str) -> dict[str, str]:
    descriptions = {}
    for title, body in _sections(text).items():
        if title not in _TOOL_SECTIONS:
            continue
        for line in body.splitlines():
            if not line.startswith("|"):
                continue
            line = _CAMERA_TAG.sub("", line)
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


def tool_description(name: str, camera: str | None = None) -> str:
    return _tool_descriptions(read_manual(camera))[name]
