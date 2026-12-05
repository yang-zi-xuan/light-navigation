"""Bounded, best-effort JSONL journal for public navigation events (Python 3.8).

Callers supply public tool arguments, results, state transitions, and selected
inference images. This module does not inspect reasoning or credentials. Only
the daemon writer touches the filesystem. Queue or disk failures must never
change whether a robot command is sent or cause a command to be retried.
"""
from datetime import datetime, timezone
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
import uuid


MAX_EVENT_BYTES = 64 * 1024
MAX_QUEUED_IMAGE_BYTES = 32 * 1024 * 1024
MAX_PART_IMAGE_BYTES = 64 * 1024 * 1024
_MAX_IMAGES_PER_ATTEMPT = 64
_CONTENT_BYTES = MAX_EVENT_BYTES - 2048
_REDACTED = "[redacted]"
_OMITTED = "[omitted image/binary data]"
_RESERVED = frozenset(("schema_version", "timestamp_ns", "timestamp", "event", "seq",
                       "stream_id", "component", "pid", "journal_health"))
_IMAGE_FIELDS = frozenset(("image_paths", "image_archive_status"))
_CORRELATION_KEYS = frozenset(("call_id", "request_id", "command_id", "task_id", "owner_id",
                               "snapshot_id", "observation_id", "input_id", "attempt_id", "tool",
                               "phase", "source"))


def default_log_dir():
    return Path(os.environ.get("ASTRA_DECISION_LOG_DIR") or os.environ.get("LONGAN_DECISION_LOG_DIR") or
                (Path(__file__).absolute().parents[2] / ".runtime" / "decision_logs"))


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


class DecisionJournal:
    """One process-local stream, retained as at most ``max_files`` JSONL files.

    Each JSONL part owns its referenced images. Metadata and images have
    separate byte targets for rotation. A single event exceeding a smaller
    target occupies its own part. Health events expose loss.
    """
    def __init__(self, component, root=None, max_queue=512, max_bytes=16 * 1024 * 1024, max_files=8, *,
                 max_queued_image_bytes=MAX_QUEUED_IMAGE_BYTES, max_part_image_bytes=MAX_PART_IMAGE_BYTES):
        for name, value in (("max_queue", max_queue), ("max_bytes", max_bytes), ("max_files", max_files),
                            ("max_queued_image_bytes", max_queued_image_bytes),
                            ("max_part_image_bytes", max_part_image_bytes)):
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError(name + " must be a positive integer")
        if not isinstance(component, str) or not component:
            raise ValueError("component must be a nonempty string")
        self.component = component[:128]
        self.root = Path(root if root is not None else default_log_dir()).expanduser().absolute()
        self.pid = os.getpid()
        self.stream_id = uuid.uuid4().hex
        safe_component = re.sub(r"[^A-Za-z0-9_.-]", "_", self.component)[:64] or "journal"
        self._prefix = "{}-{}-{}".format(safe_component, self.pid, self.stream_id)
        self.max_bytes, self.max_files = max_bytes, max_files
        self.max_queued_image_bytes, self.max_part_image_bytes = max_queued_image_bytes, max_part_image_bytes
        self._index = 0
        self._path = self.root / (self._prefix + ".000000.jsonl")
        self._paths = []
        self._file = None
        self._size = 0
        self._part_image_bytes = 0
        self._pending_image_bytes = 0
        self._repair_position = None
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
        fields.update(schema_version=1, timestamp_ns=time.time_ns(), event=event, seq=self._seq,
                      stream_id=self.stream_id, component=self.component, pid=self.pid)
        return fields

    def emit(self, event, **fields):
        """Enqueue a bounded snapshot without serialization or filesystem I/O."""
        return self._emit(event, fields)

    def emit_with_images(self, event, images, **fields):
        """Keep references to immutable JPEGs in the same order as the event sources."""
        attempt = fields.get("attempt_id")
        valid = (type(images) is tuple and 0 < len(images) <= _MAX_IMAGES_PER_ATTEMPT
                 and all(type(image) is bytes and image for image in images)
                 and isinstance(attempt, str) and re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", attempt))
        return self._emit(event, fields, images if valid else (), None if valid else "invalid_images")

    def _emit(self, event, fields, images=(), image_status=None):
        try:
            if not isinstance(event, str) or not event:
                raise ValueError("invalid event")
            snapshot = _Snapshot()
            clean = snapshot.take(fields)
            for key in _RESERVED | _IMAGE_FIELDS:
                clean.pop(key, None)
            if snapshot.truncated or len(event) > 128:
                clean["truncated"] = True
            if snapshot.redacted or snapshot.omitted:
                clean["sanitization"] = {"redacted_fields": snapshot.redacted, "omitted_fields": snapshot.omitted}
            if images and "attempt_id" not in clean:
                images, image_status = (), "invalid_images"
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
            return {"path": str(self._path), "stream_id": self.stream_id, "component": self.component,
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

    def _prepare_part(self, line_bytes, image_bytes=0):
        self.root.mkdir(parents=True, exist_ok=True)
        if self._repair_position is not None:
            with open(str(self._path), "r+b") as repair:
                repair.truncate(self._repair_position)
            self._size = self._repair_position
            self._repair_position = None
        metadata_limit = self._size + line_bytes > self.max_bytes
        image_limit = image_bytes and self._part_image_bytes + image_bytes > self.max_part_image_bytes
        if self._size and (metadata_limit or image_limit):
            if self._file is not None:
                self._file.close()
                self._file = None
            self._index += 1
            with self._lock:
                self._path = self.root / (self._prefix + ".{:06d}.jsonl".format(self._index))
            self._size = 0
            self._part_image_bytes = 0

    @staticmethod
    def _remove_tree(path):
        try:
            shutil.rmtree(str(path))
        except FileNotFoundError:
            pass

    def _append_line(self, line):
        """Worker only. Recover a partial write before appending another JSON line."""
        self._prepare_part(len(line))
        if self._file is None:
            descriptor = os.open(str(self._path), os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o600)
            self._file = os.fdopen(descriptor, "ab", buffering=0)
            if self._path not in self._paths:
                self._paths.append(self._path)
        # Retry failed pruning before writing further data, bounding retained files.
        while len(self._paths) > self.max_files:
            try:
                self._paths[0].unlink()
            except FileNotFoundError:
                pass
            self._remove_tree(self._paths[0].with_suffix(".images"))
            self._paths.pop(0)
        offset = self._size
        try:
            remaining = memoryview(line)
            while remaining:
                written = self._file.write(remaining)
                if not written:
                    raise OSError("short journal write")
                remaining = remaining[written:]
            self._size += len(line)
        except Exception:
            self._repair_position = offset
            raise

    def _image_directory(self, record):
        name = "{}-{}".format(record["seq"], record["attempt_id"])
        return self._path.with_suffix(".images") / name

    def _image_paths(self, directory, count):
        return [(directory / ("{:02d}.jpg".format(index))).relative_to(self.root).as_posix()
                for index in range(1, count + 1)]

    def _save_images(self, directory, images):
        directory.parent.mkdir(mode=0o700, exist_ok=True)
        pending = Path(tempfile.mkdtemp(prefix=".pending-", dir=str(directory.parent)))
        try:
            for index, image in enumerate(images, start=1):
                path = pending / ("{:02d}.jpg".format(index))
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
            if images:
                directory = self._image_directory(record)
                record["image_archive_status"] = "saved"
                record["image_paths"] = self._image_paths(directory, len(images))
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
                        record["image_paths"] = self._image_paths(target, len(images))
                        record, line, health = self._format_record(record, health_only)
                    self._save_images(target, images)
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
            if self._file is not None:
                try:
                    self._file.close()
                except Exception:
                    pass
                self._file = None
            return False
        if saved is not None:
            self._part_image_bytes += image_bytes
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
            if self._file is not None:
                try:
                    self._file.close()
                except Exception:
                    pass
                self._file = None


def safe_emit(journal, event, **fields):
    """Instrumentation must remain harmless even with an absent/broken journal."""
    try:
        return bool(journal is not None and journal.emit(event, **fields))
    except Exception:
        return False


def safe_emit_with_images(journal, event, images, **fields):
    """Archive exact inference JPEGs when supported by the journal."""
    try:
        archive = getattr(journal, "emit_with_images", None)
        return safe_emit(journal, event, **fields) if archive is None else bool(archive(event, images, **fields))
    except Exception:
        return False
