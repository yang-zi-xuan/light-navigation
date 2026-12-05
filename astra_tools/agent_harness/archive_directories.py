"""Automatic task directories shared by both archive workers (Python 3.8).

Directory assignment on the request lane is memory-only. Workers persist each
assignment before saving images, so a bridge restart can resume the same task.
"""
from datetime import datetime, timedelta, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile
import threading
import time


_BEIJING = timezone(timedelta(hours=8))
_TIME_DIRECTORY = re.compile(r"\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}(?:_\d{2,})?\Z")
_registries = {}
_registries_lock = threading.Lock()


def _safe_name(value):
    original = str(value)
    readable = re.sub(r"[^\w.-]+", "_", original, flags=re.UNICODE).strip("._")[:64] or "task"
    return readable + "-" + hashlib.sha256(original.encode("utf-8")).hexdigest()[:10]


def default_archive_dir():
    configured = os.getenv("LONGAN_NAVIGATION_ARCHIVE_DIR")
    if configured:
        return Path(configured).expanduser()
    checkout = Path(__file__).resolve().parents[2]
    if (checkout / "VERSIONING.md").is_file():
        return checkout / ".runtime" / "navigation_maps"
    return Path(os.getenv("XDG_STATE_HOME", str(Path.home() / ".local" / "state"))) / "longan" / "navigation_maps"


def _atomic_write(path, content):
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    descriptor, temporary = tempfile.mkstemp(prefix=".archive-", dir=str(path.parent))
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, str(path))
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def _task_key(task_id):
    return hashlib.sha256(task_id.encode("utf-8")).hexdigest()


class ArchiveDirectories:
    def __init__(self, root):
        self.root = Path(root).expanduser().absolute()
        self._lock = threading.Lock()
        self._write_lock = threading.Lock()
        self._tasks = {}
        self._persisted = set()
        self._invalid = set()
        # Startup-only reads; neither constructor creates files or directories.
        try:
            entries = list(self.root.iterdir())
        except (FileNotFoundError, NotADirectoryError):
            entries = []
        self._existing = {p.name for p in entries if p.is_dir()}
        self._used = {p.name for p in entries}
        try:
            records = list((self.root / ".tasks").glob("*.task"))
        except (FileNotFoundError, NotADirectoryError):
            records = []
        owners = {}
        for path in records:
            try:
                if path.is_symlink():
                    raise ValueError("archive task directory record must be a regular file")
                record = json.loads(path.read_text(encoding="utf-8"))
                if not isinstance(record, dict):
                    raise ValueError("invalid archive task directory record")
                task_id, directory = record.get("task_id"), record.get("directory")
                if (record.get("version") != 1 or not isinstance(task_id, str) or not task_id or
                        not isinstance(directory, str) or path.stem != _task_key(task_id) or
                        not (_TIME_DIRECTORY.fullmatch(directory) or directory == _safe_name(task_id))):
                    raise ValueError("invalid archive task directory record")
            except (OSError, ValueError):
                # Do not overwrite a damaged task identity or disable unrelated tasks.
                self._invalid.add(path.stem)
                continue
            self._used.add(directory)
            if directory in owners:
                previous = owners[directory]
                self._invalid.update((_task_key(previous), _task_key(task_id)))
                self._tasks.pop(previous, None)
                self._persisted.discard(previous)
                continue
            owners[directory] = task_id
            self._tasks[task_id] = directory
            self._persisted.add(task_id)

    def existing_tasks(self):
        """Return previously recorded task directories without assigning new ones."""
        with self._lock:
            return {task_id: self.root / self._tasks[task_id]
                    for task_id in self._persisted if _task_key(task_id) not in self._invalid}

    def directory_for(self, task_id):
        """Choose a path without touching disk or consulting the model."""
        task_id = str(task_id)
        with self._lock:
            if _task_key(task_id) in self._invalid:
                raise ValueError("invalid archive task directory record")
            if task_id not in self._tasks:
                legacy = _safe_name(task_id)
                if legacy in self._existing:
                    directory = legacy
                else:
                    date = datetime.fromtimestamp(time.time_ns() // 1000000000, _BEIJING)
                    base = date.strftime("%Y-%m-%d_%H-%M-%S")
                    directory, suffix = base, 2
                    while directory in self._used:
                        directory = "{}_{:02d}".format(base, suffix)
                        suffix += 1
                self._tasks[task_id] = directory
                self._used.add(directory)
            return self.root / self._tasks[task_id]

    def persist(self, task_id, writer):
        """Worker-only I/O; never hold the request-lane lock during a write."""
        task_id = str(task_id)
        with self._write_lock:
            with self._lock:
                if task_id in self._persisted:
                    return
                directory = self._tasks[task_id]
            record = {"version": 1, "task_id": task_id, "directory": directory,
                      "timezone": "Asia/Shanghai"}
            writer(self.root / ".tasks" / (_task_key(task_id) + ".task"),
                   json.dumps(record, ensure_ascii=False, allow_nan=False).encode("utf-8"))
            with self._lock:
                self._persisted.add(task_id)


def task_directories(root):
    """Both archive types in the bridge share one assignment per root/task."""
    root = Path(root).expanduser().absolute()
    with _registries_lock:
        if root not in _registries:
            _registries[root] = ArchiveDirectories(root)
        return _registries[root]
