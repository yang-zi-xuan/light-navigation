"""Read the single model-facing navigation manual and its tool table.

Tool schemas and live task data remain code-owned. Static descriptions are
selected from this document so native MCP and handoffs agree.

Text that only holds for one configuration carries a trailing tag comment:
``<!--pocket3-->`` or ``<!--pocket4-->`` for the selected camera, ``<!--custom-->`` or
``<!--official-->`` or ``<!--sonic-->`` for the active locomotion controller, and
``<!--arm-->`` or ``<!--sonic_arm-->`` for the selected arm-tool profile. A tagged table row
or line is dropped, and a tagged section is hidden up to the next section,
unless its tag is active. The tags themselves never reach the model. CODEX.md
links to the shared source, which holds every variant.

Python 3.8 compatible: the ROS bridge reads one section of this manual.

This file is also loaded on its own, by path and outside the package, by
robot-harness's skill generator (scripts/build-skills.mjs), which calls
``read_manual_source()`` and ``filter_manual(raw, camera)``. Sibling modules are
therefore reached through ``_sibling`` rather than a relative import.
"""
from __future__ import annotations

from functools import lru_cache
import importlib
import importlib.util
from pathlib import Path
import re
import sys


MANUAL_PATH = Path(__file__).with_name("navigation_instructions.md")
_TOOL_SECTIONS = {"原生工具"}
_TAG = re.compile(r"\s*<!--\s*([a-z0-9_]+)\s*-->\s*$")
CAMERAS = ("pocket3", "pocket4", "none")
KNOWN_TAGS = frozenset({"pocket3", "pocket4", "custom", "official", "arm", "sonic", "sonic_arm"})


def _sibling(name: str):
    """A module of this package; by path when this file was loaded without its package."""
    if __package__:
        return importlib.import_module("." + name, __package__)
    key = "_navigation_manual_" + name
    if key not in sys.modules:
        spec = importlib.util.spec_from_file_location(key, Path(__file__).with_name(name + ".py"))
        module = importlib.util.module_from_spec(spec)
        sys.modules[key] = module
        try:
            spec.loader.exec_module(module)
        except BaseException:
            del sys.modules[key]
            raise
    return sys.modules[key]


def read_manual_source() -> str:
    """The canonical CODEX.md handoff, including every tagged variant."""
    return MANUAL_PATH.read_text(encoding="utf-8")


def active_tags(camera: str | None = None, controller: str | None = None) -> tuple:
    """Tags switched on for one Pocket camera setting and one controller."""
    camera = camera or _sibling("pocket_camera").active_pocket_camera()
    if camera not in CAMERAS:
        raise ValueError("unknown Pocket camera: " + str(camera))
    tags = set(_sibling("robot_controller").features(controller))
    if camera != "none":
        tags.add(camera)
    return tuple(sorted(tags))


@lru_cache(maxsize=32)
def _filtered(text: str, tags: tuple) -> str:
    kept, skipping = [], False
    for line in text.splitlines(keepends=True):
        body = line.rstrip("\n")
        tag = _TAG.search(body)
        if tag and tag[1] not in KNOWN_TAGS:
            # A misspelt tag would silently show or hide text for every configuration.
            raise ValueError("Unknown navigation manual tag: " + tag[1])
        if body.startswith("## "):
            skipping = bool(tag) and tag[1] not in tags
        if skipping or (tag and tag[1] not in tags):
            continue
        kept.append(_TAG.sub("", body) + line[len(body):] if tag else line)
    return "".join(kept)


def filter_manual(text: str, camera: str, controller: str | None = None) -> str:
    """``text`` as one configuration reads it; the active controller when none is given."""
    return _filtered(text, active_tags(camera, controller))


def read_manual(camera: str | None = None, controller: str | None = None) -> str:
    """The manual the model receives, for the active (or given) camera and controller."""
    return _filtered(read_manual_source(), active_tags(camera, controller))


@lru_cache(maxsize=16)
def _sections(text: str) -> dict[str, str]:
    matches = list(re.finditer(r"^## ([^\n]+)\n", text, re.MULTILINE))
    result = {}
    for index, match in enumerate(matches):
        title = _TAG.sub("", match[1]).strip()
        if title in result:
            raise ValueError("Duplicate navigation manual section: " + title)
        end = matches[index + 1].start() if index + 1 < len(matches) else len(text)
        result[title] = text[match.end():end].strip()
    return result


def section(title: str, camera: str | None = None, controller: str | None = None) -> str:
    """Select a section of the current MCP navigation manual."""
    return _sections(read_manual(camera, controller))[title]


@lru_cache(maxsize=16)
def _tool_descriptions(text: str) -> dict[str, str]:
    descriptions = {}
    for title, body in _sections(text).items():
        if title not in _TOOL_SECTIONS:
            continue
        for line in body.splitlines():
            if not line.startswith("|"):
                continue
            line = _TAG.sub("", line)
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


def tool_description(name: str, camera: str | None = None, controller: str | None = None) -> str:
    return _tool_descriptions(read_manual(camera, controller))[name]
