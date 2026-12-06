"""Bounded, best-effort JSONL journal for public navigation events (Python 3.8).

Callers supply public tool arguments, results, state transitions, and selected
inference images. This module does not inspect reasoning or credentials. Only
the daemon writer touches the filesystem. Queue or disk failures must never
change whether a robot command is sent or cause a command to be retried.
"""
from base64 import b64decode
from dataclasses import dataclass, field
from datetime import datetime, timedelta, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import queue
import re
import shutil
import tempfile
import threading
import time
from typing import Optional
import uuid


MAX_EVENT_BYTES = 64 * 1024
MAX_QUEUED_IMAGE_BYTES = 32 * 1024 * 1024
MAX_PART_IMAGE_BYTES = 64 * 1024 * 1024
_MAX_IMAGES_PER_EVENT = 64
_CONTENT_BYTES = MAX_EVENT_BYTES - 2048
_REDACTED = "[redacted]"
_OMITTED = "[omitted image/binary data]"
_RESERVED = frozenset(("schema_version", "timestamp_ns", "timestamp", "event", "seq",
                       "stream_id", "component", "pid", "journal_health"))
_IMAGE_FIELDS = frozenset(("image_paths", "image_archive_status", "image_mime_types"))
_CORRELATION_KEYS = frozenset(("call_id", "request_id", "command_id", "task_id", "owner_id",
                               "snapshot_id", "observation_id", "input_id", "attempt_id", "tool",
                               "phase", "source", "archive_model", "task_started_at_ns"))
_ARCHIVE_MODELS = ("codex", "doubao", "lightnav", "ros_bridge")
_ARCHIVE_TIMEZONE = timezone(timedelta(hours=8))
_IMAGE_BATCH_KEYS = ("attempt_id", "observation_id", "call_id")
_PRIORITY_FIELDS = ("archive_model", "task_id", "task_started_at_ns") + _IMAGE_BATCH_KEYS
_IMAGE_EXTENSIONS = {"image/jpeg": ".jpg", "image/png": ".png"}
_IMAGE_BATCH_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}\Z")


def default_log_dir():
    return Path(os.environ.get("ASTRA_DECISION_LOG_DIR") or os.environ.get("LONGAN_DECISION_LOG_DIR") or
                (Path(__file__).absolute().parents[2] / ".runtime" / "decision_logs"))


def task_directory(root, model, task_id=None, task_started_at_ns=None):
    """Share a real task start time and directory name across logging processes."""
    if model not in _ARCHIVE_MODELS:
        raise ValueError("unknown archive model")
    directory = Path(root) / model
    if not isinstance(task_id, str) or not task_id or type(task_started_at_ns) is not int or task_started_at_ns <= 0:
        return directory / "_service"
    try:
        date = datetime.fromtimestamp(task_started_at_ns // 1000000000, _ARCHIVE_TIMEZONE)
    except (OverflowError, OSError, ValueError):
        return directory / "_service"
    digest = hashlib.sha256(task_id.encode("utf-8", "surrogatepass")).hexdigest()[:12]
    return directory / (date.strftime("%Y-%m-%d_%H-%M-%S") + "_" + digest)


def _image_name(index, mime_type):
    return "{:02d}{}".format(index, _IMAGE_EXTENSIONS[mime_type])


def _image_batch_id(fields):
    for key in _IMAGE_BATCH_KEYS:
        value = fields.get(key)
        if isinstance(value, str) and _IMAGE_BATCH_ID.fullmatch(value):
            return value
    return None


class _Snapshot:
    """Bound traversal as well as output; never call arbitrary objects' repr."""
    def __init__(self):
        self.nodes = 512
        self.characters = 32768
        self.truncated = False
        self.redacted = []
        self.omitted = []

    @staticmethod
    def _note(collection, path):
        if len(collection) < 32:
            collection.append(path[:256])

    def take(self, value, path="", depth=0, ancestors=None):
        self.nodes -= 1
        if self.nodes < 0 or depth > 8:
            self.truncated = True
            return "[truncated]"
        if value is None or isinstance(value, bool):
            return value
        if isinstance(value, int):
            if value.bit_length() <= 256:
                return value
            self.truncated = True
            return "[oversized integer]"
        if isinstance(value, float):
            if math.isfinite(value):
                return value
            self.truncated = True
            return "[non-finite number]"
        if isinstance(value, str):
            if value[:64].lower().startswith("data:"):
                self._note(self.omitted, path)
                return _OMITTED
            limit = min(4096, max(0, self.characters))
            clipped = value[:limit]
            self.characters -= len(clipped)
            if len(value) > limit:
                self.truncated = True
                clipped += "[truncated]"
            return clipped
        if isinstance(value, (bytes, bytearray, memoryview)):
            self._note(self.omitted, path)
            return _OMITTED
        if not isinstance(value, (dict, list, tuple)):
            self.truncated = True
            return "[unsupported value]"
        ancestors = set() if ancestors is None else ancestors
        if id(value) in ancestors:
            self.truncated = True
            return "[circular value]"
        ancestors.add(id(value))
        try:
            if isinstance(value, (list, tuple)):
                result = []
                for index, item in enumerate(value):
                    if index >= 64 or self.nodes <= 0:
                        self.truncated = True
                        break
                    result.append(self.take(item, path + "/" + str(index), depth + 1, ancestors))
                return result
            result = {}
            image = (isinstance(value.get("type"), str) and value.get("type") == "image" or
                     isinstance(value.get("mime_type", value.get("mimeType")), str) and
                     value.get("mime_type", value.get("mimeType", "")).startswith("image/"))
            for index, (key, item) in enumerate(value.items()):
                if index >= 64 or self.nodes <= 0:
                    self.truncated = True
                    break
                if not isinstance(key, (str, int, bool)) and key is not None:
                    self.truncated = True
                    continue
                if isinstance(key, int) and key.bit_length() > 256:
                    self.truncated = True
                    continue
                key = str(key)
                if len(key) > 128:
                    self.truncated = True
                    key = key[:128]
                normalized = key.lower().replace("-", "_")
                field = path + "/" + key
                # Observation tokens are public geometry bindings, not API
                # credentials; keep them to link a decision to its exact view.
                secret = (normalized in ("token", "authorization", "cookie", "set_cookie", "apikey") or
                          normalized.endswith("_token") and normalized != "observation_token" or any(part in normalized for part in
                          ("password", "passwd", "secret", "credential", "api_key", "private_key")))
                hidden = normalized in ("analysis", "reasoning", "reasoning_content", "hidden_reasoning",
                                         "internal_reasoning", "chain_of_thought", "internal_analysis")
                if secret or hidden:
                    result[key] = _REDACTED
                    self._note(self.redacted, field)
                elif ("base64" in normalized or normalized in ("b64", "image_data", "image_bytes") or
                      image and normalized == "data"):
                    result[key] = _OMITTED
                    self._note(self.omitted, field)
                else:
                    result[key] = self.take(item, field, depth + 1, ancestors)
            return result
        finally:
            ancestors.remove(id(value))


def _encode(record):
    return (json.dumps(record, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n").encode("utf-8")


def _bounded_record(record):
    line = _encode(record)
    if len(line) <= _CONTENT_BYTES:
        return record, line

    # Keep correlation fields when dense Unicode or metadata exceeds the budget.
    reduced = {key: value for key, value in record.items() if key in _RESERVED or key in _CORRELATION_KEYS}
    reduced.update(truncated=True, truncation_reason="event_byte_limit")
    line = _encode(reduced)
    if len(line) <= _CONTENT_BYTES:
        return reduced, line

    reduced = {key: value for key, value in record.items() if key in _RESERVED}
    reduced.update(truncated=True, truncation_reason="event_byte_limit")
    return reduced, _encode(reduced)


@dataclass
class _TaskParts:
    path: Path
    index: int = 0
    paths: list = field(default_factory=list)
    size: int = 0
    image_bytes: int = 0
    repair_position: Optional[int] = None


class DecisionJournal:
    """One process-local stream with up to ``max_files`` JSONL parts per task.

    Each JSONL part owns its referenced images. Metadata and images have
    separate byte targets for rotation. A single event exceeding a smaller
    target occupies its own part. Health events expose loss.
    """
    def __init__(self, component, root=None, max_queue=512, max_bytes=16 * 1024 * 1024, max_files=8, *,
                 max_queued_image_bytes=MAX_QUEUED_IMAGE_BYTES, max_part_image_bytes=MAX_PART_IMAGE_BYTES,
                 archive_model=None):
        for name, value in (("max_queue", max_queue), ("max_bytes", max_bytes), ("max_files", max_files),
                            ("max_queued_image_bytes", max_queued_image_bytes),
                            ("max_part_image_bytes", max_part_image_bytes)):
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError(name + " must be a positive integer")
        if not isinstance(component, str) or not component:
            raise ValueError("component must be a nonempty string")
        if archive_model is not None and archive_model not in _ARCHIVE_MODELS:
            raise ValueError("unknown archive model")
        self.component = component[:128]
        self.archive_model = archive_model
        self.root = Path(root if root is not None else default_log_dir()).expanduser().absolute()
        self.pid = os.getpid()
        self.stream_id = uuid.uuid4().hex
        safe_component = re.sub(r"[^A-Za-z0-9_.-]", "_", self.component)[:64] or "journal"
        self._prefix = "{}-{}-{}".format(safe_component, self.pid, self.stream_id)
        self.max_bytes, self.max_files = max_bytes, max_files
        self.max_queued_image_bytes, self.max_part_image_bytes = max_queued_image_bytes, max_part_image_bytes
        directory = task_directory(self.root, archive_model) if archive_model else self.root
        self._part = _TaskParts(directory / (self._prefix + ".000000.jsonl"))
        self._streams = {directory: self._part}
        self._file = None
        self._pending_image_bytes = 0
        self._queue = queue.Queue(maxsize=max_queue)
        self._lock = threading.Lock()
        self._closed = False
        self._active = 0
        self._seq = 0
        self._dropped = 0
        self._write_errors = 0
        self._last_error = None
        self._reported = (0, 0)
        self._worker = threading.Thread(target=self._run, name="decision-journal-" + safe_component, daemon=True)
        self._worker.start()

    def _record_locked(self, event, fields):
        self._seq += 1
        if fields.get("archive_model") not in _ARCHIVE_MODELS:
            fields.pop("archive_model", None)
            if self.archive_model:
                fields["archive_model"] = self.archive_model
        fields.update(schema_version=1, timestamp_ns=time.time_ns(), event=event, seq=self._seq,
                      stream_id=self.stream_id, component=self.component, pid=self.pid)
        return fields

    def emit(self, event, **fields):
        """Enqueue a bounded snapshot without serialization or filesystem I/O."""
        return self._emit(event, fields)

    def emit_with_images(self, event, images, **fields):
        """Enqueue ordered JPEG/PNG payloads as raw bytes or base64 strings."""
        mime_types = fields.get("image_mime_types")
        valid = (type(images) is tuple and 0 < len(images) <= _MAX_IMAGES_PER_EVENT
                 and all((type(image) is bytes or type(image) is str and image.isascii()) and image for image in images)
                 and _image_batch_id(fields) is not None
                 and (mime_types is None or isinstance(mime_types, (list, tuple))
                      and len(mime_types) == len(images)
                      and all(isinstance(mime, str) and mime in _IMAGE_EXTENSIONS for mime in mime_types)))
        if not valid:
            return self._emit(event, fields, image_status="invalid_images")
        return self._emit(event, fields, images=images,
                          mime_types=tuple(mime_types) if mime_types is not None else ("image/jpeg",) * len(images))

    def _emit(self, event, fields, images=(), mime_types=(), image_status=None):
        try:
            if not isinstance(event, str) or not event:
                raise ValueError("invalid event")
            snapshot = _Snapshot()
            context = {key: fields[key] for key in _PRIORITY_FIELDS if key in fields}
            clean = snapshot.take({**context, **fields})
            for key in _RESERVED | _IMAGE_FIELDS:
                clean.pop(key, None)
            if snapshot.truncated or len(event) > 128:
                clean["truncated"] = True
            if snapshot.redacted or snapshot.omitted:
                clean["sanitization"] = {"redacted_fields": snapshot.redacted, "omitted_fields": snapshot.omitted}
            if images and _image_batch_id(clean) is None:
                images, image_status = (), "invalid_images"
            if images:
                clean["image_mime_types"] = mime_types
            image_bytes = sum(map(len, images))
            with self._lock:
                record = self._record_locked(event[:128], clean)
                if self._closed:
                    self._dropped += 1
                    return False
                if image_bytes + self._pending_image_bytes > self.max_queued_image_bytes:
                    images, image_bytes = (), 0
                    image_status = "queue_budget"
                if image_status is not None:
                    record["image_archive_status"] = image_status
                try:
                    self._queue.put_nowait((record, images, image_bytes))
                except queue.Full:
                    self._dropped += 1
                    return False
                self._pending_image_bytes += image_bytes
                if image_status is not None:
                    self._dropped += 1
            return True
        except Exception:
            with self._lock:
                self._dropped += 1
            return False

    def status(self):
        with self._lock:
            return {"path": str(self._part.path), "stream_id": self.stream_id, "component": self.component,
                    "pid": self.pid, "dropped": self._dropped, "write_errors": self._write_errors,
                    "pending": self._queue.qsize() + self._active, "closed": self._closed,
                    "pending_image_bytes": self._pending_image_bytes,
                    "last_error": self._last_error, "worker_alive": self._worker.is_alive()}

    def close(self, timeout=2):
        """Stop accepting events and drain within the caller's wait budget."""
        with self._lock:
            self._closed = True
        if threading.current_thread() is self._worker:
            return False
        self._worker.join(max(0, timeout))
        return not self._worker.is_alive()

    def _select_task(self, record):
        model = record.get("archive_model")
        directory = (task_directory(self.root, model, record.get("task_id"), record.get("task_started_at_ns"))
                     if model else self.root)
        if directory == self._part.path.parent:
            return
        self._close_file()
        with self._lock:
            if directory not in self._streams:
                self._streams[directory] = _TaskParts(directory / (self._prefix + ".000000.jsonl"))
            self._part = self._streams[directory]

    def _close_file(self):
        if self._file is not None:
            stream, self._file = self._file, None
            stream.close()

    def _prepare_part(self, line_bytes, image_bytes=0):
        part = self._part
        part.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        if part.repair_position is not None:
            with open(str(part.path), "r+b") as repair:
                repair.truncate(part.repair_position)
            part.size = part.repair_position
            part.repair_position = None
        metadata_limit = part.size + line_bytes > self.max_bytes
        image_limit = image_bytes and part.image_bytes + image_bytes > self.max_part_image_bytes
        if part.size and (metadata_limit or image_limit):
            self._close_file()
            part.index += 1
            with self._lock:
                part.path = part.path.parent / (self._prefix + ".{:06d}.jsonl".format(part.index))
            part.size = 0
            part.image_bytes = 0

    @staticmethod
    def _remove_tree(path):
        try:
            shutil.rmtree(str(path))
        except FileNotFoundError:
            pass

    def _append_line(self, line):
        """Append to the part already selected by the worker."""
        part = self._part
        if self._file is None:
            descriptor = os.open(str(part.path), os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
            self._file = os.fdopen(descriptor, "ab", buffering=0)
            if not part.paths or part.path != part.paths[-1]:
                part.paths.append(part.path)
        # Retry failed pruning before writing further data, bounding retained files.
        while len(part.paths) > self.max_files:
            try:
                part.paths[0].unlink()
            except FileNotFoundError:
                pass
            self._remove_tree(part.paths[0].with_suffix(".images"))
            part.paths.pop(0)
        offset = part.size
        try:
            remaining = memoryview(line)
            while remaining:
                written = self._file.write(remaining)
                if not written:
                    raise OSError("short journal write")
                remaining = remaining[written:]
            part.size += len(line)
        except Exception:
            part.repair_position = offset
            raise

    def _image_directory(self, record):
        name = "{}-{}".format(record["seq"], _image_batch_id(record))
        return self._part.path.with_suffix(".images") / name

    def _image_paths(self, directory, mime_types):
        return [(directory / _image_name(index, mime)).relative_to(self._part.path.parent).as_posix()
                for index, mime in enumerate(mime_types, start=1)]

    def _save_images(self, directory, images, mime_types):
        directory.parent.mkdir(mode=0o700, exist_ok=True)
        pending = Path(tempfile.mkdtemp(prefix=".pending-", dir=str(directory.parent)))
        try:
            for index, (image, mime) in enumerate(zip(images, mime_types), start=1):
                path = pending / _image_name(index, mime)
                descriptor = os.open(str(path), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
                with os.fdopen(descriptor, "wb") as stream:
                    if stream.write(image) != len(image):
                        raise OSError("short image write")
            os.replace(str(pending), str(directory))
        finally:
            self._remove_tree(pending)

    def _image_lost(self, error=None):
        with self._lock:
            self._dropped += 1
            if error is not None:
                self._write_errors += 1
                self._last_error = type(error).__name__

    def _format_record(self, record, health_only):
        with self._lock:
            health = (self._dropped, self._write_errors)
            previous = self._reported
            last_error = self._last_error
        seconds, nanos = divmod(record["timestamp_ns"], 1_000_000_000)
        date = datetime.fromtimestamp(seconds, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S")
        record["timestamp"] = "{}.{:09d}Z".format(date, nanos)
        record, line = _bounded_record(record)
        if health != previous or health_only:
            record["journal_health"] = {"gap": health != previous, "dropped": health[0],
                "write_errors": health[1], "dropped_since_last_report": health[0] - previous[0],
                "write_errors_since_last_report": health[1] - previous[1], "last_error": last_error}
            line = _encode(record)
        if len(line) > MAX_EVENT_BYTES:
            raise ValueError("journal event exceeds the byte limit")
        return record, line, health

    def _write(self, record, health_only=False, images=(), image_bytes=0):
        saved = None
        try:
            self._select_task(record)
            if any(type(image) is str for image in images):
                try:
                    images = tuple(b64decode(image, validate=True) if type(image) is str else image for image in images)
                except ValueError:
                    images = ()
                if not images or not all(images):
                    self._image_lost()
                    images = ()
                    record["image_archive_status"] = "invalid_images"
                else:
                    image_bytes = sum(map(len, images))
            if images:
                directory = self._image_directory(record)
                mime_types = record["image_mime_types"]
                record["image_archive_status"] = "saved"
                record["image_paths"] = self._image_paths(directory, mime_types)
            record, line, health = self._format_record(record, health_only)
            if images and "image_paths" not in record:
                self._image_lost()
                record["image_archive_status"] = "event_byte_limit"
                record, line, health = self._format_record(record, health_only)
            elif images:
                try:
                    self._prepare_part(len(line), image_bytes)
                    target = self._image_directory(record)
                    if target != directory:
                        record["image_paths"] = self._image_paths(target, mime_types)
                        record, line, health = self._format_record(record, health_only)
                    self._save_images(target, images, mime_types)
                    saved = target
                except OSError as exc:
                    self._image_lost(exc)
                    record.pop("image_paths", None)
                    record["image_archive_status"] = "write_error"
                    record, line, health = self._format_record(record, health_only)
        except Exception as exc:
            with self._lock:
                self._dropped += int(not health_only)
                self._last_error = type(exc).__name__
            return False
        try:
            if saved is None:
                self._prepare_part(len(line))
            self._append_line(line)
        except Exception as exc:
            if saved is not None:
                try:
                    self._remove_tree(saved)
                except OSError:
                    pass
            with self._lock:
                self._write_errors += 1
                if not health_only:
                    self._dropped += 1
                self._last_error = type(exc).__name__
            try:
                self._close_file()
            except Exception:
                pass
            return False
        if saved is not None:
            self._part.image_bytes += image_bytes
        with self._lock:
            self._reported = health
        return True

    def _run(self):
        try:
            while True:
                try:
                    item, images, image_bytes = self._queue.get(timeout=0.05)
                except queue.Empty:
                    with self._lock:
                        # emit holds the same lock while reserving its seq and enqueueing.
                        if not self._queue.empty():
                            continue
                        closing = self._closed
                        if (self._dropped, self._write_errors) != self._reported:
                            item = self._record_locked("journal_health", {})
                        else:
                            item = None
                        self._active = int(item is not None)
                    if item is not None:
                        self._write(item, health_only=True)
                        with self._lock:
                            self._active = 0
                    if closing:
                        break
                    continue
                with self._lock:
                    self._active = 1
                try:
                    self._write(item, images=images, image_bytes=image_bytes)
                finally:
                    images = ()
                    with self._lock:
                        self._active = 0
                        self._pending_image_bytes -= image_bytes
                    self._queue.task_done()
        finally:
            try:
                self._close_file()
            except Exception:
                pass


def safe_emit(journal, event, **fields):
    """Instrumentation must remain harmless even with an absent/broken journal."""
    try:
        return bool(journal is not None and journal.emit(event, **fields))
    except Exception:
        return False


def safe_emit_with_images(journal, event, images, **fields):
    """Archive exact image bytes when supported by the journal."""
    try:
        archive = getattr(journal, "emit_with_images", None)
        return safe_emit(journal, event, **fields) if archive is None else bool(archive(event, images, **fields))
    except Exception:
        return False
