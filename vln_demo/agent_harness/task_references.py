"""Explicit task attachments and one-time reference-image understanding.

The shared folder is an input library, never another task's memory database.
Only validated files explicitly named by the user are copied into task memory.
Original image bytes and model-generated descriptions remain separate records.
"""
from __future__ import annotations

import asyncio
import base64
from dataclasses import dataclass, field
import hashlib
import inspect
import io
import json
import math
import os
from pathlib import Path, PureWindowsPath
import shlex
import time
import uuid
import warnings

from .legacy_api_contract import REFERENCE_INSTRUCTIONS


class TaskInputError(ValueError):
    pass


class ReferenceImportError(ValueError):
    pass


class ReferenceInitializationError(RuntimeError):
    def __init__(self, message, context=None):
        super().__init__(message)
        self.context = context


@dataclass
class ParsedTaskInput:
    prompt: str
    images: list[str] = field(default_factory=list)


def parse_task_input(argv: list[str]) -> ParsedTaskInput:
    """Parse already-tokenized CLI arguments; ``--`` ends attachment flags."""
    if not isinstance(argv, list) or any(not isinstance(item, str) for item in argv):
        raise TaskInputError("任务参数必须是已经分词的字符串列表")
    words, images = [], []
    flags = True
    index = 0
    while index < len(argv):
        value = argv[index]
        if flags and value == "--":
            flags = False
        elif flags and value == "--image":
            index += 1
            if (index >= len(argv) or not argv[index] or argv[index] in {"--", "--image"}
                    or argv[index].startswith("--image=")):
                raise TaskInputError("--image 后需要一个图片路径；含空格的路径请使用引号")
            images.append(argv[index])
        elif flags and value.startswith("--image="):
            path = value.partition("=")[2]
            if not path:
                raise TaskInputError("--image= 后需要一个图片路径")
            images.append(path)
        else:
            words.append(value)
        index += 1
    return ParsedTaskInput(" ".join(words), images)


def parse_interactive_input(text: str) -> ParsedTaskInput:
    """Keep ordinary prose byte-for-byte; shell parsing is only for image flags."""
    if not isinstance(text, str):
        raise TaskInputError("任务输入必须是文字")
    # Ordinary prose can contain unmatched quotes or backslashes. Do not run it
    # through a shell tokenizer unless it actually contains an attachment flag.
    import re
    if re.search(r"(?:^|\s)--image(?:=|\s|$)", text) is None:
        return ParsedTaskInput(text, [])
    try:
        words = shlex.split(text, posix=True)
    except ValueError as exc:
        raise TaskInputError("图片参数的引号未闭合，请将含空格的图片路径放在完整引号中") from exc
    parsed = parse_task_input(words)
    return parsed if parsed.images else ParsedTaskInput(text, [])


@dataclass
class TaskReference:
    reference_id: str
    name: str
    source_path: str
    source_request_id: str
    image_record_id: str
    image_id: str
    description_record_id: str | None = None
    status: str = "pending"
    error: str | None = None
    mime_type: str = ""
    width: int = 0
    height: int = 0
    imported_at_unix_ns: int = 0
    sha256: str = ""
    annotation_record_id: str | None = None
    annotation_version: int | None = None
    label: str | None = None
    annotation_status: str = "pending"

    def index(self) -> dict:
        """A persistent short reminder, never the description or image itself."""
        return {"role": "task_reference", "reference_id": self.reference_id, "name": self.name,
                "source_path": self.source_path, "source_request_id": self.source_request_id,
                "image_record_id": self.image_record_id, "image_id": self.image_id,
                "description_record_id": self.description_record_id, "status": self.status}


def reference_index(refs, store=None) -> list[dict]:
    result = []
    for reference in refs:
        entry = reference.index()
        if store is not None:
            lookup = getattr(store, "latest_image_annotation", None)
            annotation = lookup(reference.image_id) if callable(lookup) else None
            if isinstance(annotation, dict):
                entry["latest_annotation"] = {key: annotation[key] for key in ("label", "record_id", "version")}
        elif reference.annotation_record_id is not None:
            entry["latest_annotation"] = {"label": reference.label, "record_id": reference.annotation_record_id,
                                          "version": reference.annotation_version}
        result.append(entry)
    return result


def _shared_root(shared_root=None) -> Path:
    configured = shared_root if shared_root is not None else os.getenv("VLN_SHARED_KNOWLEDGE_DIR")
    return Path(configured).expanduser().resolve() if configured else (
        Path(__file__).resolve().parents[2] / "shared_knowledge").resolve()


def ensure_shared_directories(shared_root=None) -> Path:
    root = _shared_root(shared_root)
    for name in ("images", "documents", "rules"):
        (root / name).mkdir(parents=True, exist_ok=True)
    return root


def _validated_image(path_text, root):
    if not isinstance(path_text, str) or not path_text.strip():
        raise ReferenceImportError("参考图片路径不能为空")
    if PureWindowsPath(path_text).drive or "\\" in path_text:
        raise ReferenceImportError("请使用机器人共享资料目录内的Linux路径，不能直接读取Windows路径")
    try:
        original = Path(path_text).expanduser()
        resolved = (original if original.is_absolute() else root / original).resolve()
        relative = resolved.relative_to(root).as_posix()
        if not resolved.is_file():
            raise ReferenceImportError("参考图片不存在或不是普通文件：" + relative)
        payload = resolved.read_bytes()
    except ReferenceImportError:
        raise
    except ValueError as exc:
        raise ReferenceImportError("参考图片必须位于共享资料目录内") from exc
    except OSError as exc:
        raise ReferenceImportError("无法读取共享资料目录中的参考图片") from exc
    # Pillow is optional for ordinary text tasks and is loaded only here.
    try:
        from PIL import Image
        with warnings.catch_warnings():
            warnings.simplefilter("error", Image.DecompressionBombWarning)
            with Image.open(io.BytesIO(payload)) as image:
                image_format = image.format
                if image_format not in {"JPEG", "PNG", "WEBP", "GIF"}:
                    raise ReferenceImportError("仅支持静态JPEG、PNG、WEBP或GIF图片")
                if getattr(image, "is_animated", False) or getattr(image, "n_frames", 1) != 1:
                    raise ReferenceImportError("参考图片必须是静态图片，不能使用动画")
                image.verify()
            with Image.open(io.BytesIO(payload)) as image:
                image.load()
                width, height = image.size
                if width <= 0 or height <= 0:
                    raise ReferenceImportError("参考图片尺寸无效")
    except ReferenceImportError:
        raise
    except ImportError as exc:
        raise ReferenceImportError("导入参考图片需要Pillow；普通文字任务不受影响") from exc
    except Exception as exc:
        raise ReferenceImportError("参考图片损坏、无法解码或尺寸过大：" + relative) from exc
    mime = {"JPEG": "image/jpeg", "PNG": "image/png", "WEBP": "image/webp", "GIF": "image/gif"}[image_format]
    return relative, payload, mime, width, height


def import_references(store, paths, request_id, offset=0, shared_root=None) -> list[TaskReference]:
    """Validate every input first, then archive each original image unchanged."""
    if not isinstance(paths, list):
        raise ReferenceImportError("图片路径必须是列表")
    if not paths:
        return []
    if not isinstance(request_id, str) or not request_id.strip():
        raise ReferenceImportError("参考图片必须关联当前输入编号")
    if isinstance(offset, bool) or not isinstance(offset, int) or offset < 0:
        raise ReferenceImportError("参考图片编号偏移无效")
    root = _shared_root(shared_root)
    if not root.is_dir():
        raise ReferenceImportError("共享资料目录不存在，请先将参考图片放入该目录")
    validated = [_validated_image(path, root) for path in paths]
    result = []
    for ordinal, (relative, payload, mime, width, height) in enumerate(validated, offset + 1):
        reference_id = "ref_" + str(ordinal).zfill(4) + "_" + uuid.uuid4().hex[:12]
        imported_at = time.time_ns()
        name = Path(relative).name
        digest = hashlib.sha256(payload).hexdigest()
        content = {"role": "task_reference", "reference_id": reference_id,
                   "source_request_id": request_id, "source_path": relative, "name": name,
                   "mime_type": mime, "width": width, "height": height, "sha256": digest,
                   "imported_at_unix_ns": imported_at,
                   "image": {"type": "image", "mimeType": mime, "data": base64.b64encode(payload).decode("ascii")}}
        record_id = store.add_record("task_reference", content, cycle=0, source="user_reference")
        image_ids = store.get_record(record_id)["image_ids"]
        if len(image_ids) != 1:
            raise ReferenceImportError("参考图片归档未生成唯一图片编号")
        result.append(TaskReference(reference_id, name, relative, request_id, record_id, image_ids[0],
                                    mime_type=mime, width=width, height=height,
                                    imported_at_unix_ns=imported_at, sha256=digest))
    return result


@dataclass
class ReferenceInitializationContext:
    store: object
    prompt: str
    request_id: str
    references: list[TaskReference]
    reference_initialization: bool = True
    cycle: int = 0
    record_ids: list[str] = field(default_factory=list)
    prompt_record_ids: list[str] = field(default_factory=list)
    model_record_ids: list[str] = field(default_factory=list)
    status: str = "pending"
    error: str | None = None
    model_requests: int = 0


def _initialization_error(exc):
    if isinstance(exc, ReferenceInitializationError):
        return str(exc)
    if isinstance(exc, asyncio.CancelledError):
        return "参考图片预理解已取消"
    if isinstance(exc, (TimeoutError, asyncio.TimeoutError)):
        return "参考图片预理解超过任务剩余时间"
    # API exception messages can echo credentials or request bodies. Preserve
    # the exception class/status, while public model input/output is archived
    # separately by the hooks instead of dumping a provider exception object.
    status = getattr(exc, "status_code", None)
    suffix = f"（HTTP {status}）" if isinstance(status, int) and not isinstance(status, bool) else ""
    return "参考图片预理解失败：" + type(exc).__name__ + suffix


def plain(value):
    """Preserve public structured values without repr/truncation or hidden reasoning."""
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if hasattr(value, "model_dump"):
        return plain(value.model_dump(mode="json", by_alias=True))
    if isinstance(value, dict):
        if value.get("type") == "reasoning":
            return {"type": "reasoning", "summary": plain(value.get("summary", []))}
        return {str(key): plain(child) for key, child in value.items()
                if key not in {"encrypted_content", "reasoning_content"}}
    if isinstance(value, (list, tuple)):
        return [plain(child) for child in value]
    if hasattr(value, "__dict__"):
        return plain(vars(value))
    raise TypeError("Unsupported public record value: " + type(value).__name__)


async def understand_references(store, refs, prompt, model, model_settings, deadline) -> None:
    """One isolated, tool-free SDK run; failure never silently drops an image."""
    if not refs:
        return
    context = ReferenceInitializationContext(store, prompt, refs[0].source_request_id, list(refs),
        record_ids=[ref.image_record_id for ref in refs])
    try:
        from agents import Agent, ModelSettings, RunConfig, RunHooks, Runner
        from pydantic import BaseModel, ConfigDict, field_validator

        class ReferenceDescription(BaseModel):
            # Keep the advertised wire schema strict, but tolerate provider-added
            # descriptive fields locally. The original response (including any
            # extras) is archived by on_llm_end before SDK output validation.
            model_config = ConfigDict(extra="ignore")
            reference_id: str
            name: str
            label: str | None = None
            summary: str | None = None
            description: str

            @field_validator("label", "summary", mode="before")
            @classmethod
            def optional_public_text(cls, value):
                return value if isinstance(value, str) else None

        class ReferenceDescriptions(BaseModel):
            model_config = ConfigDict(extra="forbid")
            references: list[ReferenceDescription]

        ReferenceDescriptions.model_rebuild(_types_namespace={"ReferenceDescription": ReferenceDescription})

        class Hooks(RunHooks):
            async def on_llm_start(self, wrapper, agent, system_prompt, input_items):
                state = wrapper.context
                if state.model_requests:
                    raise ReferenceInitializationError("参考图片预理解只允许一次模型请求", state)
                if time.monotonic() >= deadline:
                    raise TimeoutError()
                state.model_requests += 1
                record_id = store.add_record("model_request", {
                    "phase": "reference_initialization", "source_request_id": state.request_id,
                    "system_prompt": system_prompt, "input_items": plain(input_items), "tools": [],
                    "model": str(agent.model), "model_settings": plain(agent.model_settings.to_json_dict()),
                    "model_request": state.model_requests}, cycle=0, source="reference_initialization",
                    refs=[ref.image_record_id for ref in refs], image_bindings=[ref.image_id for ref in refs])
                state.record_ids.append(record_id)
                state.prompt_record_ids.append(record_id)

            async def on_llm_end(self, wrapper, agent, response):
                state = wrapper.context
                record_id = store.add_record("model_response", {
                    "phase": "reference_initialization", "source_request_id": state.request_id,
                    "output": plain(response.output), "usage": plain(getattr(response, "usage", None)),
                    "response_id": getattr(response, "response_id", None), "model_request": state.model_requests},
                    cycle=0, source="reference_initialization")
                state.record_ids.append(record_id)
                state.model_record_ids.append(record_id)

        if len({ref.source_request_id for ref in refs}) != 1 or len({ref.reference_id for ref in refs}) != len(refs):
            raise ReferenceInitializationError("参考图片必须属于同一次输入，且编号不能重复", context)
        if isinstance(deadline, bool) or not isinstance(deadline, (int, float)) or math.isnan(deadline):
            raise ReferenceInitializationError("参考图片预理解的任务截止时间无效", context)
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError()
        parts = [{"type": "input_text", "text": "用户任务文字原文：\n" + prompt}]
        for reference in refs:
            metadata, original = store.get_image(reference.image_id)
            parts.append({"type": "input_text", "text": json.dumps(reference.index(), ensure_ascii=False)})
            parts.append({"type": "input_image", "image_url": "data:" + metadata["mime_type"]
                          + ";base64," + base64.b64encode(original).decode("ascii")})
        context.status = "running"
        agent = Agent(name="Task reference initialization", instructions=REFERENCE_INSTRUCTIONS,
                      model=model, model_settings=model_settings if model_settings is not None else ModelSettings(),
                      tools=[], mcp_servers=[], output_type=ReferenceDescriptions)
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError()
        pending = Runner.run(agent, [{"role": "user", "content": parts}], context=context,
                             hooks=Hooks(), max_turns=1, run_config=RunConfig(tracing_disabled=True))
        result = await pending if math.isinf(remaining) else await asyncio.wait_for(pending, timeout=remaining)
        output = result.final_output
        if not isinstance(output, ReferenceDescriptions):
            raise ReferenceInitializationError("参考图片预理解没有返回约定的结构化说明", context)
        returned = [item.reference_id for item in output.references]
        if len(returned) != len(set(returned)) or set(returned) != {ref.reference_id for ref in refs}:
            raise ReferenceInitializationError("参考图片预理解返回的编号有遗漏、重复或未知编号", context)
        for item in output.references:
            if not item.name.strip() or not item.description.strip():
                raise ReferenceInitializationError("每张参考图片都必须有非空名称和详细说明", context)
        by_id = {item.reference_id: item for item in output.references}
        for reference in refs:
            item = by_id[reference.reference_id]
            content = {"phase": "reference_initialization", "role": "reference_description",
                       "model_generated": True, "not_live_observation": True,
                       "reference_id": reference.reference_id, "source_request_id": reference.source_request_id,
                       "source_path": reference.source_path, "image_record_id": reference.image_record_id,
                       "image_id": reference.image_id, "name": item.name, "description": item.description}
            record_id = store.add_record("reference_description", content, cycle=0, source="reference_initialization",
                                         refs=[reference.image_record_id, reference.image_id])
            context.record_ids.append(record_id)
            reference.description_record_id, reference.name = record_id, item.name
            if isinstance(item.label, str) and item.label.strip() and isinstance(item.summary, str) and item.summary.strip():
                annotation = store.add_image_annotation(reference.image_id, item.label, item.summary,
                    cycle=0, model_request=context.model_requests,
                    model_record_id=context.model_record_ids[-1] if context.model_record_ids else None,
                    source_request_id=reference.source_request_id)
                reference.annotation_record_id = annotation["record_id"]
                reference.annotation_version = annotation["version"]
                reference.label, reference.annotation_status = item.label, "ready"
                context.record_ids.append(annotation["record_id"])
            else:
                reference.annotation_status = "missing"
                missing_id = store.add_record("image_annotation_missing", {
                    "phase": "reference_initialization", "reference_id": reference.reference_id,
                    "image_id": reference.image_id, "source_request_id": reference.source_request_id,
                    "model_request": context.model_requests,
                    "model_record_id": context.model_record_ids[-1] if context.model_record_ids else None,
                    "status": "missing", "error": "模型未提供有效的短标签和图片总结；详细说明仍有效"},
                    cycle=0, source="reference_initialization", refs=[reference.image_id, record_id])
                context.record_ids.append(missing_id)
        for reference in refs:
            reference.status, reference.error = "ready", None
        context.status = "ready"
    except BaseException as exc:
        message = _initialization_error(exc)
        context.status, context.error = "failed", message
        for reference in refs:
            reference.status, reference.error = "failed", message
        try:
            record_id = store.add_record("reference_initialization_error", {
                "phase": "reference_initialization", "source_request_id": context.request_id,
                "error": message, "error_type": type(exc).__name__, "references": reference_index(refs)},
                cycle=0, source="reference_initialization", refs=[ref.image_record_id for ref in refs])
            context.record_ids.append(record_id)
        except Exception:
            pass
        if isinstance(exc, (asyncio.CancelledError, KeyboardInterrupt, SystemExit)):
            raise
        raise ReferenceInitializationError(message, context) from exc
    finally:
        finalize = getattr(context, "trace_finalize", None)
        if callable(finalize):
            try:
                result = finalize(context)
                if inspect.isawaitable(result):
                    await result
            except Exception:
                # Rendering is optional. It must not turn ready references into
                # failed references, mask a model failure, or trigger retries.
                pass
