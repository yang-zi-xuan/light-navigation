"""Read navigation journals, observation archives and legacy SQLite tasks."""
from contextlib import contextmanager
from dataclasses import dataclass, replace
import hashlib
import json
import os
from pathlib import Path, PureWindowsPath
import sqlite3

from .archive_directories import ArchiveDirectories, default_archive_dir
from .decision_journal import default_log_dir, task_directory
from .memory_store import MemoryStore


_JOURNAL_MODELS = ("codex", "doubao", "lightnav", "ros_bridge")
_IMAGE_EXTENSIONS = {"image/jpeg": ".jpg", "image/png": ".png"}


@dataclass(frozen=True)
class ArchivedTask:
    task_id: str
    directory: Path
    format: str
    model_directories: tuple = ()
    previous_observations: tuple = ()
    task_started_at_ns: int = None

    def describe(self):
        summary = {"task_id": self.task_id, "name": self.directory.name, "format": self.format}
        if self.model_directories:
            summary.update(models=[directory.parent.name for directory in self.model_directories],
                           task_started_at_ns=self.task_started_at_ns)
        return summary

    def matches_directory_name(self, name):
        return self.directory.name == name or any(path.name == name for path in self.previous_observations)

    @contextmanager
    def open(self):
        if self.format == "sqlite":
            store = MemoryStore.open_readonly(self.directory, self.task_id)
            try:
                yield store
            finally:
                store.close()
            return
        readers = []
        for directory in self.model_directories:
            model = directory.parent.name
            readers.append(JournalReader(directory, self.task_id, model))
            readers.append(InformationReader(directory / "提取信息", self.task_id, model))
        observations = (self.directory,) if self.format == "information" else self.previous_observations
        readers.extend(InformationReader(path / "提取信息", self.task_id) for path in observations)
        yield FileArchiveReader(self.task_id, readers)


def _directories(directory):
    if directory.is_dir() and not directory.is_symlink():
        return sorted(child for child in directory.iterdir()
                      if child.is_dir() and not child.is_symlink())
    return []


def _legacy_tasks(root):
    children = _directories(root)
    databases = [root, *_directories(root / "memory"), *children]
    for run in children:
        databases.extend(_directories(run / "memory"))
    for directory in databases:
        if directory.is_symlink() or not (directory / "memory.sqlite3").is_file():
            continue
        try:
            store = MemoryStore.open_existing_readonly(directory)
        except (OSError, ValueError, sqlite3.Error):
            continue
        task_id = store.task_id
        store.close()
        yield ArchivedTask(task_id, directory, "sqlite")


def _information_tasks(root):
    if root.is_symlink() or (root / ".tasks").is_symlink():
        return
    registered = {directory: task_id for task_id, directory in ArchiveDirectories(root).existing_tasks().items()}
    candidates = [root, *_directories(root)]
    for directory in candidates:
        records = directory / "提取信息"
        if not records.is_dir() or records.is_symlink():
            continue
        task_id = registered.get(directory)
        if task_id is None:
            first = next(InformationReader(records)._records(), None)
            if first is not None:
                task_id = first[1]["task_id"]
        if task_id:
            yield ArchivedTask(task_id, directory, "information")


def _journal_tasks(root):
    if root.is_symlink():
        return []
    tasks = {}
    for model in _JOURNAL_MODELS:
        for directory in _directories(root / model):
            if directory.name == "_service":
                continue
            readers = (JournalReader(directory, archive_model=model), InformationReader(directory / "提取信息"))
            first = next((record for reader in readers for _, record in reader._records()
                          if task_directory(root, model, record["task_id"], record.get("task_started_at_ns")) == directory),
                         None)
            if first is None:
                continue
            task_id = first["task_id"]
            key = (task_id, directory.name)
            task = tasks.setdefault(key, ArchivedTask(task_id, directory, "journal"))
            tasks[key] = replace(task, model_directories=(*task.model_directories, directory),
                                 task_started_at_ns=first["task_started_at_ns"])
    return list(tasks.values())


def _roots():
    configured = os.getenv("ASTRA_TASK_ARCHIVE_ROOT") or os.getenv("VLN_MEMORY_DIR")
    if configured:
        return [Path(configured).expanduser().absolute()]
    package = Path(__file__).resolve().parents[1]
    checkout = package.parent
    traces = os.getenv("VLN_TRACE_DIR")
    legacy = [Path(traces).expanduser()] if traces else [
        package / "traces", checkout / "vln_demo" / "traces", checkout / ".runtime" / "traces",
    ]
    return list(dict.fromkeys(path.absolute() for path in (default_archive_dir(), *legacy)))


def archived_tasks():
    tasks = {}
    for root in _roots():
        if not root.is_dir() or root.is_symlink():
            continue
        for task in (*_information_tasks(root), *_legacy_tasks(root)):
            tasks.setdefault((task.task_id, task.directory, task.format), task)
    journals = _journal_tasks(default_log_dir().expanduser().absolute())
    by_id = {}
    for index, task in enumerate(journals):
        by_id.setdefault(task.task_id, []).append(index)
    for key, task in list(tasks.items()):
        matches = by_id.get(task.task_id, [])
        if task.format == "information" and len(matches) == 1:
            index = matches[0]
            journal = journals[index]
            journals[index] = replace(journal, previous_observations=(*journal.previous_observations, task.directory))
            tasks.pop(key)
    return sorted([*tasks.values(), *journals], key=lambda task: (task.directory.name, task.task_id), reverse=True)


def find_task(tasks, identifier):
    matches = [task for task in tasks if task.task_id == identifier]
    if not matches:
        matches = [task for task in tasks if task.matches_directory_name(identifier)]
    if len(matches) != 1:
        raise ValueError("task not found or ambiguous")
    return matches[0]


@dataclass(frozen=True)
class ArchivedImage:
    directory: Path
    relative_path: str
    metadata: dict

    def read(self):
        relative = PureWindowsPath(self.relative_path)
        if (relative.anchor or ".." in relative.parts
                or relative.suffix.lower() != _IMAGE_EXTENSIONS[self.metadata["mime_type"]]):
            raise KeyError("image not found")
        path = self.directory
        for part in relative.parts:
            path = path / part
            if path.is_symlink():
                raise KeyError("image not found")
        if not path.is_file():
            raise KeyError("image not found")
        payload = path.read_bytes()
        expected = self.metadata.get("sha256")
        if expected and hashlib.sha256(payload).hexdigest() != expected:
            raise ValueError("archive image integrity check failed")
        return payload


def _record_metadata(record, **fields):
    context = {key: record[key] for key in ("task_id", "task_started_at_ns", "request_id", "attempt_id") if key in record}
    return {**context, **fields}


class InformationReader:
    def __init__(self, directory, task_id=None, archive_model=None):
        self.directory = directory
        self.task_id = task_id
        self.archive_model = archive_model

    def _records(self):
        if not self.directory.is_dir() or self.directory.is_symlink():
            return
        for file in sorted(self.directory.glob("*.json")):
            if file.is_symlink() or not file.is_file():
                continue
            try:
                text = file.read_bytes().decode("utf-8")
                record = json.loads(text)
            except (OSError, ValueError):
                continue
            if (not isinstance(record, dict) or record.get("kind") != "information"
                    or not isinstance(record.get("observation_id"), str)
                    or not isinstance(record.get("task_id"), str) or not record["task_id"]
                    or not isinstance(record.get("images"), list)):
                continue
            if self.task_id is None or self.task_id == record["task_id"]:
                yield text, record

    def _images(self, record):
        for image in record["images"]:
            if (isinstance(image, dict) and image.get("status") == "saved"
                    and isinstance(image.get("source"), str)
                    and type(image.get("image_index")) is int
                    and isinstance(image.get("path"), str)):
                mime_type = image.get("mime_type", "image/jpeg")
                if not isinstance(mime_type, str) or mime_type not in _IMAGE_EXTENSIONS:
                    continue
                image_id = f'{record["observation_id"]}:{image["image_index"]}'
                metadata = {key: value for key, value in image.items() if key != "path"}
                metadata.update(image_id=image_id, mime_type=mime_type)
                yield image_id, ArchivedImage(self.directory, PureWindowsPath(image["path"]).name, metadata)

    def entries(self):
        for text, record in self._records():
            images = dict(self._images(record))
            metadata = _record_metadata(record, record_id=record["observation_id"], kind="information",
                                        source=record.get("tool"), created_at_ns=record.get("returned_ns"),
                                        image_ids=list(images))
            if self.archive_model:
                metadata["archive_model"] = self.archive_model
            yield text, metadata, images


class JournalReader:
    def __init__(self, directory, task_id=None, archive_model=None):
        self.directory = directory
        self.task_id = task_id
        self.archive_model = archive_model

    def _records(self):
        for path in sorted(self.directory.glob("*.jsonl")):
            if path.is_symlink() or not path.is_file():
                continue
            try:
                with path.open("rb") as stream:
                    for line in stream:
                        if not line.endswith(b"\n"):
                            continue
                        try:
                            text = line.rstrip(b"\r\n").decode("utf-8")
                            record = json.loads(text)
                        except ValueError:
                            continue
                        if (isinstance(record, dict) and isinstance(record.get("event"), str)
                                and isinstance(record.get("task_id"), str) and record["task_id"]
                                and self.task_id in (None, record["task_id"])
                                and record.get("archive_model") == self.archive_model
                                and isinstance(record.get("stream_id"), str) and type(record.get("seq")) is int):
                            yield text, record
            except OSError:
                # A writer may rotate a part during discovery or pagination.
                continue

    def _images(self, record, record_id):
        paths = record.get("image_paths")
        mime_types = record.get("image_mime_types")
        sources = record.get("image_sources")
        descriptors = record.get("images")
        capture_stamps = record.get("frame_capture_stamps_ns")
        stamps = record.get("frame_stamps_ns")
        if record.get("image_archive_status") != "saved" or not isinstance(paths, list):
            return
        for index, path in enumerate(paths):
            mime_type = mime_types[index] if isinstance(mime_types, list) and index < len(mime_types) else "image/jpeg"
            if (not isinstance(path, str) or not isinstance(mime_type, str)
                    or mime_type not in _IMAGE_EXTENSIONS):
                continue
            image_id = f"{record_id}:{index}"
            source = self.archive_model
            if isinstance(sources, list) and index < len(sources) and isinstance(sources[index], str):
                source = sources[index]
            elif isinstance(descriptors, list) and index < len(descriptors) and isinstance(descriptors[index], dict):
                source = descriptors[index].get("source") or source
            metadata = {"image_id": image_id, "mime_type": mime_type, "image_index": index, "source": source}
            if isinstance(capture_stamps, list) and index < len(capture_stamps):
                metadata["capture_stamp_ns"] = capture_stamps[index]
            if isinstance(stamps, list) and index < len(stamps):
                metadata["stamp_ns"] = stamps[index]
            yield image_id, ArchivedImage(self.directory, path, metadata)

    def entries(self):
        for text, record in self._records():
            record_id = f'journal:{record["stream_id"]}:{record["seq"]}'
            images = dict(self._images(record, record_id))
            metadata = _record_metadata(record, record_id=record_id, kind="journal", source=self.archive_model,
                                        archive_model=self.archive_model, event=record["event"],
                                        created_at_ns=record.get("timestamp_ns"), image_ids=list(images))
            yield text, metadata, images


class FileArchiveReader:
    def __init__(self, task_id, readers):
        self.task_id = task_id
        self.readers = readers

    def _entries(self):
        for reader in self.readers:
            yield from reader.entries()

    @staticmethod
    def _sort_key(record):
        created = record["created_at_ns"]
        return (created if type(created) is int else 0, record["record_id"])

    def overview(self, offset=0, limit=20):
        records = sorted((row for _, row, _ in self._entries()), key=self._sort_key, reverse=True)
        by_kind = {"information": 0} if len(self.readers) == 1 and isinstance(self.readers[0], InformationReader) else {}
        for row in records:
            kind = row["kind"]
            by_kind[kind] = by_kind.get(kind, 0) + 1
        end = offset + limit
        return {"task_id": self.task_id,
                "counts": {"records": len(records), "images": sum(len(row["image_ids"]) for row in records),
                           "by_kind": by_kind},
                "recent": records[offset:end], "next_offset": end if end < len(records) else None}

    def list_records(self, kind=None, cycle=None, source=None, offset=0, limit=20, image_id=None, latest_only=False):
        records = []
        if cycle is None and not latest_only:
            for _, row, _ in self._entries():
                if (kind in (None, row["kind"]) and source in (None, row["source"], row.get("archive_model"))
                        and (image_id is None or image_id in row["image_ids"])):
                    records.append(row)
        records.sort(key=self._sort_key)
        end = offset + limit
        return {"task_id": self.task_id, "records": records[offset:end],
                "next_offset": end if end < len(records) else None}

    def read_text(self, record_id, offset=0, limit=16000):
        for text, row, _ in self._entries():
            if row["record_id"] == record_id:
                end = offset + limit
                return {**row, "text": text[offset:end], "offset": offset,
                        "total_chars": len(text), "next_offset": end if end < len(text) else None}
        raise KeyError("record not found")

    def get_image(self, image_id):
        for _, row, images in self._entries():
            image = images.get(image_id)
            if image is not None:
                metadata = {key: row[key] for key in ("task_id", "task_started_at_ns", "record_id", "archive_model",
                                                       "created_at_ns", "request_id", "attempt_id") if key in row}
                return {**metadata, **image.metadata}, image.read()
        raise KeyError("image not found")
