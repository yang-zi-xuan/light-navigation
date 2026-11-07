"""One default navigation manual, with explicit custom-library compatibility.

The default library delivers the complete manual in the base prompt. Custom
libraries retain their bounded, versioned tool-note delivery after execution.
"""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path, PurePosixPath, PureWindowsPath
from typing import Mapping

from .navigation_manual import read_manual, section
from .legacy_api_contract import tool_description


class PromptLibraryError(ValueError):
    """The configured local prompt library is invalid or unavailable."""


@dataclass(frozen=True)
class _Document:
    document_id: str
    title: str
    version: str
    text: str

    def metadata(self) -> dict:
        return {"document_id": self.document_id, "title": self.title, "version": self.version}


class PromptLibrary:
    def __init__(self, directory: Path | None = None):
        default_directory = Path(__file__).resolve().parents[1] / "agent_context"
        self.directory = (Path(directory) if directory is not None else default_directory).resolve()
        self.single_source = directory is None or self.directory == default_directory.resolve()
        if self.single_source:
            self._documents = {
                "phone_camera": "设备与观测", "pocket3": "设备与观测", "realsense": "设备与观测",
                "lidar_navigation": "坐标与选点", "phone_navigation": "手机导航",
                "memory": "参考与归档", "direct_motion": "原生工具", "sensor_status": "设备与观测",
            }
            self._tools = {}
            return
        if not self.directory.is_dir():
            raise PromptLibraryError("Shared prompt directory is unavailable")
        try:
            catalog = json.loads(self._read_relative("catalog.json").decode("utf-8-sig"))
        except (ValueError, UnicodeError) as exc:
            raise PromptLibraryError("Invalid shared prompt catalog") from exc
        if not isinstance(catalog, dict):
            raise PromptLibraryError("The shared prompt catalog must be an object")
        self._documents = catalog.get("documents")
        self._tools = catalog.get("tools")
        if not isinstance(self._documents, dict) or not isinstance(self._tools, dict):
            raise PromptLibraryError("The prompt catalog requires tools and documents objects")
        for document_id, entry in self._documents.items():
            if (not isinstance(document_id, str) or not document_id or
                    any(character in document_id for character in "\r\n[]") or
                    not isinstance(entry, dict) or not isinstance(entry.get("title"), str) or
                    not entry["title"].strip()):
                raise PromptLibraryError("Invalid document metadata")
            self._resolve_relative(entry.get("path"))
        for tool_name, entry in self._tools.items():
            if (not isinstance(tool_name, str) or not tool_name or
                    not isinstance(entry, dict) or not isinstance(entry.get("brief"), str) or
                    not entry["brief"].strip() or "document" not in entry):
                raise PromptLibraryError("Invalid tool metadata")
            document_id = entry["document"]
            if document_id is not None and (not isinstance(document_id, str) or
                                            document_id not in self._documents):
                raise PromptLibraryError("Tool references an unknown document: " + tool_name)

    def _resolve_relative(self, relative: str) -> Path:
        if not isinstance(relative, str) or not relative:
            raise PromptLibraryError("Prompt paths must be non-empty relative paths")
        posix = PurePosixPath(relative)
        if (posix.is_absolute() or PureWindowsPath(relative).drive or "\\" in relative or
                ".." in posix.parts):
            raise PromptLibraryError("Prompt paths must stay inside the shared prompt directory")
        target = (self.directory / relative).resolve()
        try:
            target.relative_to(self.directory)
        except ValueError as exc:
            raise PromptLibraryError("Prompt path resolves outside the shared prompt directory") from exc
        return target

    def _read_relative(self, relative: str) -> bytes:
        target = self._resolve_relative(relative)
        try:
            return target.read_bytes()
        except OSError as exc:
            raise PromptLibraryError("Prompt file is unavailable: " + relative) from exc

    def _tool(self, tool_name: str) -> dict:
        if self.single_source:
            brief = tool_description(tool_name)
            document = (None if tool_name in {"answer_user", "finish_navigation"} else
                        "memory" if tool_name.startswith("memory_") or tool_name == "observe_phone_history" else
                        "pocket3" if "pocket3" in tool_name or tool_name == "robot_camera" else
                        "direct_motion" if tool_name in {"step", "robot_move"} else
                        "sensor_status" if tool_name in {"sensor_health", "robot_observe"} else
                        "realsense" if tool_name in {"observe_d435", "observe_realsense_color"} else
                        "lidar_navigation" if "lidar" in tool_name or tool_name.startswith("robot_") else
                        "phone_navigation" if "navigation" in tool_name or "coarse_location" in tool_name else
                        "phone_camera")
            return {"brief": brief, "document": document}
        if not isinstance(tool_name, str) or tool_name not in self._tools:
            raise KeyError("Unknown tool: " + str(tool_name))
        return self._tools[tool_name]

    def _snapshot(self, document_id: str) -> _Document:
        if self.single_source:
            if document_id not in self._documents:
                raise KeyError("Unknown document: " + str(document_id))
            title = self._documents[document_id]
            text = section(title)
            return _Document(document_id, title, hashlib.sha256(text.encode("utf-8")).hexdigest(), text)
        if not isinstance(document_id, str) or document_id not in self._documents:
            raise KeyError("Unknown document: " + str(document_id))
        entry = self._documents[document_id]
        payload = self._read_relative(entry["path"])
        try:
            text = payload.decode("utf-8")
        except UnicodeError as exc:
            raise PromptLibraryError("Document must be UTF-8: " + document_id) from exc
        return _Document(document_id, entry["title"], hashlib.sha256(payload).hexdigest(), text)

    def base_instructions(self, backend: str) -> str:
        if backend not in {"lidar", "direct"}:
            raise ValueError("Unknown motion backend: " + str(backend))
        if self.single_source:
            return read_manual()
        try:
            return "\n\n".join(self._read_relative(relative).decode("utf-8").strip() for relative in
                                ("core.md", "profile.md", "rules/" + backend + ".md"))
        except UnicodeError as exc:
            raise PromptLibraryError("Shared instructions must be UTF-8") from exc

    def short_description(self, tool_name: str) -> str:
        """Return selection guidance only; no mandatory manual-reading step."""
        return self._tool(tool_name)["brief"]

    def document_for_tool(self, tool_name: str) -> str | None:
        return self._tool(tool_name)["document"]

    def document_version(self, document_id: str) -> str:
        return self._snapshot(document_id).version

    def read_document(self, document_id: str) -> str:
        return self._snapshot(document_id).text

    def tool_snapshot(self, tool_name: str) -> _Document | None:
        """Read only the operation actually called, never its topic's manual."""
        if self.document_for_tool(tool_name) is None:
            return None
        if self.single_source:
            text = tool_description(tool_name)
            return _Document("tool:" + tool_name, tool_name,
                             hashlib.sha256(text.encode("utf-8")).hexdigest(), text)
        payload = self._read_relative("tool_notes/" + tool_name + ".md")
        try:
            text = payload.decode("utf-8")
        except UnicodeError as exc:
            raise PromptLibraryError("Tool note must be UTF-8: " + tool_name) from exc
        return _Document("tool:" + tool_name, tool_name,
                         hashlib.sha256(payload).hexdigest(), text)


class ManualContext:
    """Session-local cache of called-operation notes, not task memories.

    Loaded snapshots are stable until that document is loaded by another tool
    result. Thus a result's manual reference and the rendered model instructions
    agree even if a file is edited between those two operations. The cache is
    diagnostic only: model delivery uses actual results, never an LRU replay.
    """

    def __init__(self, library: PromptLibrary | None = None, max_documents: int = 4):
        if isinstance(max_documents, bool) or not isinstance(max_documents, int) or max_documents < 1:
            raise ValueError("max_documents must be a positive integer")
        self.library = library if library is not None else PromptLibrary()
        self.max_documents = max_documents
        self._active: OrderedDict[str, _Document] = OrderedDict()

    def load_tools(self, tool_names: list[str]) -> dict:
        """Internal loading only. Receipt metadata deliberately omits bodies."""
        if not isinstance(tool_names, list) or not tool_names:
            raise ValueError("tool_names must be a non-empty list")
        names = list(dict.fromkeys(tool_names))
        # Resolve only named operations. Related, uncalled tools are not read,
        # formatted or included just because they share a documentation topic.
        documents = [snapshot for tool in names
                     if (snapshot := self.library.tool_snapshot(tool)) is not None]
        if len(documents) > self.max_documents:
            raise ValueError("Requested manuals exceed the active document limit")
        # Prepare first: an unknown/missing document cannot partially alter the
        # active context or evict an existing manual.
        for document in documents:
            self._active[document.document_id] = document
            self._active.move_to_end(document.document_id)
        evicted = []
        while len(self._active) > self.max_documents:
            document_id, _ = self._active.popitem(last=False)
            evicted.append(document_id)
        return {"ok": True, "loaded": [document.metadata() for document in documents], "evicted": evicted}

    def manual_for_result(self, tool_name: str) -> dict | None:
        """Attach details to an actual result, never delay or execute its tool."""
        if getattr(self.library, "single_source", False):
            return None  # The complete canonical manual is already in the base prompt.
        if self.library.document_for_tool(tool_name) is None:
            return None
        self.load_tools([tool_name])
        document = self._active["tool:" + tool_name]
        return {"type": "tool_manual", **document.metadata(), "text": document.text}

    def render(self) -> tuple[str, dict[str, str]]:
        if not self._active:
            return "", {}
        blocks = []
        versions = {}
        for document in self._active.values():
            versions[document.document_id] = document.version
            blocks.append("[工具说明 " + document.document_id + " version=" + document.version + "]\n" +
                          document.title + "\n" + document.text.strip() + "\n[/工具说明]")
        return "[当前按需工具说明]\n" + "\n\n".join(blocks) + "\n[/当前按需工具说明]", versions

    def required_version(self, tool_name: str) -> tuple[str, str] | None:
        """Metadata query only; this method grants no execution permission."""
        document = self.library.tool_snapshot(tool_name)
        return None if document is None else (document.document_id, document.version)

    def visible_for(self, tool_name: str, visible_versions: Mapping[str, str]) -> bool:
        """Whether a snapshot matches current files, for diagnostics only."""
        try:
            required = self.required_version(tool_name)
            return required is None or visible_versions.get(required[0]) == required[1]
        except (KeyError, PromptLibraryError, AttributeError):
            return False

    def touch(self, tool_name: str) -> None:
        document_id = "tool:" + tool_name
        if document_id in self._active:
            self._active.move_to_end(document_id)
