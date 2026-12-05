"""Read task archives already written by Astra or the legacy SQLite store."""
from contextlib import contextmanager
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path, PureWindowsPath
import sqlite3

from .archive_directories import ArchiveDirectories, default_archive_dir
from .information_archive import MIME_TYPE, SOURCES
from .memory_store import MemoryStore


@dataclass(frozen=True)
class ArchivedTask:
    task_id: str
    directory: Path
    format: str

    def describe(self):
        return {"task_id": self.task_id, "name": self.directory.name, "format": self.format}

    @contextmanager
    def open(self):
        if self.format == "information":
            yield InformationReader(self.directory / "提取信息", self.task_id)
        else:
            store = MemoryStore.open_readonly(self.directory, self.task_id)
            try:
                yield store
            finally:
                store.close()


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
    return sorted(tasks.values(), key=lambda task: (task.directory.name, task.task_id), reverse=True)


def find_task(tasks, identifier):
    matches = [task for task in tasks if task.task_id == identifier]
    if not matches:
        matches = [task for task in tasks if task.directory.name == identifier]
    if len(matches) != 1:
        raise ValueError("task not found or ambiguous")
    return matches[0]


class InformationReader:
    def __init__(self, directory, task_id=None):
        self.directory = directory
        self.task_id = task_id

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
                    or not isinstance(record.get("task_id"), str)
                    or not isinstance(record.get("images"), list)):
                continue
            if self.task_id is None or self.task_id == record["task_id"]:
                yield text, record

    @staticmethod
    def _images(record):
        for image in record["images"]:
            if (isinstance(image, dict) and image.get("status") == "saved"
                    and isinstance(image.get("source"), str) and image["source"] in SOURCES
                    and type(image.get("image_index")) is int
                    and isinstance(image.get("path"), str)):
                yield f'{record["observation_id"]}:{image["image_index"]}', image

    def _metadata(self, record):
        return {
            "task_id": record["task_id"], "record_id": record["observation_id"], "kind": "information",
            "source": record.get("tool"), "created_at_ns": record.get("returned_ns"),
            "image_ids": [image_id for image_id, _ in self._images(record)],
        }

    def overview(self, offset=0, limit=20):
        records = [self._metadata(record) for _, record in self._records()]
        end = offset + limit
        return {"task_id": self.task_id,
                "counts": {"records": len(records), "images": sum(len(row["image_ids"]) for row in records),
                           "by_kind": {"information": len(records)}},
                "recent": records[::-1][offset:end], "next_offset": end if end < len(records) else None}

    def list_records(self, kind=None, cycle=None, source=None, offset=0, limit=20, image_id=None, latest_only=False):
        records = []
        if cycle is None and not latest_only and kind in (None, "information"):
            for _, record in self._records():
                row = self._metadata(record)
                if source in (None, row["source"]) and (image_id is None or image_id in row["image_ids"]):
                    records.append(row)
        end = offset + limit
        return {"task_id": self.task_id, "records": records[offset:end],
                "next_offset": end if end < len(records) else None}

    def read_text(self, record_id, offset=0, limit=16000):
        for text, record in self._records():
            if record["observation_id"] == record_id:
                end = offset + limit
                return {**self._metadata(record), "text": text[offset:end], "offset": offset,
                        "total_chars": len(text), "next_offset": end if end < len(text) else None}
        raise KeyError("record not found")

    def get_image(self, image_id):
        for _, record in self._records():
            for candidate, image in self._images(record):
                if candidate != image_id:
                    continue
                filename = PureWindowsPath(image["path"]).name
                path = self.directory / filename
                if (path.suffix.lower() != ".jpg" or path.is_symlink() or not path.is_file()
                        or path.resolve().parent != self.directory.resolve()):
                    raise KeyError("image not found")
                payload = path.read_bytes()
                if image.get("sha256") and hashlib.sha256(payload).hexdigest() != image["sha256"]:
                    raise ValueError("archive image integrity check failed")
                return ({key: value for key, value in image.items() if key != "path"}
                        | {"image_id": image_id, "task_id": self.task_id,
                           "record_id": record["observation_id"], "mime_type": MIME_TYPE}, payload)
        raise KeyError("image not found")
