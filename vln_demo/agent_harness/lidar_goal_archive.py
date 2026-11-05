"""Asynchronous, task-grouped radar pictures for dispatched navigation points.

This observer never publishes motion. Its callback and enqueue methods perform
no filesystem work, and failures remain archive metadata rather than command
failures. Python 3.8 is supported by the persistent ROS bridge.
"""
import base64
import copy
from collections import deque
from datetime import datetime, timezone
import hashlib
import io
import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time

from PIL import Image

from .archive_directories import _safe_name, task_directories
from .lidar_goal_trace import GoalOverlayUnavailable, render_goal_overlay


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


class LidarGoalArchive:
    def __init__(self, root=None, wait_timeout_s=5.0):
        self.root = Path(root if root is not None else default_archive_dir()).expanduser().absolute()
        self.wait_timeout_s = float(wait_timeout_s)
        if not math.isfinite(self.wait_timeout_s) or self.wait_timeout_s < 0:
            raise ValueError("invalid archive wait timeout")
        self._directories = task_directories(self.root)
        self._condition = threading.Condition()
        self._jobs = {}
        self._pending = deque()
        self._snapshots = deque(maxlen=32)
        self._closed = False
        self._worker = threading.Thread(target=self._run, name="lidar-goal-archive", daemon=True)
        self._worker.start()

    def enqueue(self, payload, receipt, *, submitted_ns, map_session_id):
        """Queue once per wire command ID; never wait for a picture or disk."""
        try:
            command_id = payload.get("goal_id") or payload.get("request_id")
            if not isinstance(command_id, str) or not command_id:
                return {"status": "error", "error": "missing_command_id"}
            with self._condition:
                old = self._jobs.get(command_id)
                if old is not None:
                    return dict(old["description"])
                if self._closed:
                    return {"status": "error", "error": "archive_closed", "command_id": command_id}
            context = payload.get("archive_context")
            context = context if isinstance(context, dict) else {}
            task_id = context.get("task_id") or payload.get("owner_id") or "unclassified"
            request_id = context.get("request_id") or command_id
            operation = payload.get("operation")
            kind = "intermediate" if operation == 1 else "final" if operation in (2, 5) else "goal"
            valid_stamp = isinstance(submitted_ns, int) and not isinstance(submitted_ns, bool) and submitted_ns > 0
            stamp = submitted_ns if valid_stamp else time.time_ns()
            try:
                date = datetime.fromtimestamp(stamp // 1000000000, timezone.utc).strftime("%Y%m%dT%H%M%S")
            except (OverflowError, OSError, ValueError):
                valid_stamp = False
                stamp = time.time_ns()
                date = datetime.fromtimestamp(stamp // 1000000000, timezone.utc).strftime("%Y%m%dT%H%M%S")
            basename = "{}.{:09d}Z_{}_{}_{}".format(date, stamp % 1000000000, kind, _safe_name(request_id),
                                                hashlib.sha256(command_id.encode("utf-8")).hexdigest()[:12])
            directory = self._directories.directory_for(task_id) / "决策"
            description = {"status": "queued", "command_id": command_id, "task_id": str(task_id),
                           "directory": str(directory), "record_path": str(directory / (basename + ".json")),
                           "source_image_path": str(directory / (basename + "_radar.png")),
                           "image_path": str(directory / (basename + "_target.png"))}
            record = {"version": 1, "command_id": command_id, "task_id": str(task_id),
                      "request_id": str(request_id), "tool": context.get("tool"), "kind": kind,
                      "submitted_ns": submitted_ns, "enqueued_ns": time.time_ns(),
                      "map_session_id": map_session_id, "payload": copy.deepcopy(payload),
                      "receipt": copy.deepcopy(receipt),
                      "target": {key: copy.deepcopy(payload[key]) for key in
                                 ("x", "y", "has_yaw", "yaw", "waypoint_id", "before_id", "clear_intermediates")
                                 if key in payload}}
            job = {"record": record, "description": description,
                   "deadline": time.monotonic() + self.wait_timeout_s,
                   "invalid": ("invalid_submitted_timestamp" if not valid_stamp else
                               "missing_map_session" if not isinstance(map_session_id, str) or not map_session_id else None)}
            with self._condition:
                old = self._jobs.get(command_id)
                if old is not None:
                    return dict(old["description"])
                if self._closed:
                    return {"status": "error", "error": "archive_closed", "command_id": command_id}
                self._jobs[command_id] = job
                self._pending.append(job)
                self._condition.notify_all()
            return dict(description)
        except Exception as exc:
            return {"status": "error", "error": "archive_enqueue_failed", "exception": type(exc).__name__}

    def update_snapshot(self, snapshot):
        """Retain an immutable ROS snapshot reference; no drawing or file I/O.

        The caller must not mutate its parsed snapshot after this call. Images
        are immutable base64 strings; only the worker copies small metadata.
        """
        if not isinstance(snapshot, dict):
            return
        with self._condition:
            if not self._closed:
                self._snapshots.append(snapshot)
                self._condition.notify_all()

    def lookup(self, command_id):
        with self._condition:
            job = self._jobs.get(command_id)
            return dict(job["description"]) if job is not None else None

    def close(self):
        """Wake pending waits and bound shutdown even if filesystem I/O stalls."""
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        if threading.current_thread() is not self._worker:
            self._worker.join(timeout=1.0)

    def _select(self, job):
        if job["invalid"]:
            return None, job["invalid"]
        record = job["record"]
        changed = False
        for snapshot in self._snapshots:
            stamp = snapshot.get("rendered_stamp_ns")
            if not isinstance(stamp, int) or isinstance(stamp, bool) or stamp < record["submitted_ns"]:
                continue
            if snapshot.get("map_session_id") == record["map_session_id"]:
                return snapshot, None
            if snapshot.get("map_session_id"):
                changed = True
        if changed:
            return None, "map_session_changed"
        if self._closed:
            return None, "archive_closed"
        if time.monotonic() >= job["deadline"]:
            return None, "post_submit_snapshot_timeout"
        return None, None

    def _run(self):
        while True:
            with self._condition:
                selected = None
                for job in self._pending:
                    snapshot, error = self._select(job)
                    if snapshot is not None or error:
                        selected = (job, snapshot, error)
                        self._pending.remove(job)
                        break
                if selected is None:
                    if self._closed and not self._pending:
                        return
                    timeout = min((job["deadline"] - time.monotonic() for job in self._pending), default=1.0)
                    self._condition.wait(timeout=max(0.001, timeout))
                    continue
            self._save(*selected)

    def _save(self, job, snapshot, error):
        record = job["record"]
        description = dict(job["description"])
        try:
            self._directories.persist(record["task_id"], _atomic_write)
        except Exception as exc:
            description.update(status="error", error="archive_record_write_failed", exception=type(exc).__name__)
            with self._condition:
                job["description"] = description
                job.pop("record", None)
                self._condition.notify_all()
            return
        status = "missing" if error else "saved"
        try:
            if snapshot is not None:
                images = snapshot.get("images", {})
                view = next((name for name in ("overview", "local") if isinstance(images, dict) and images.get(name)), None)
                if view is None:
                    raise GoalOverlayUnavailable("map_image_unavailable", "No radar PNG in post-submit snapshot")
                metadata = copy.deepcopy({key: value for key, value in snapshot.items() if key != "images"})
                metadata["view"] = view
                record["snapshot"] = metadata
                source_png = base64.b64decode(images[view], validate=True)
                try:
                    with Image.open(io.BytesIO(source_png)) as source:
                        if source.format != "PNG":
                            raise ValueError("radar source must be PNG")
                        source.verify()
                except Exception as exc:
                    raise GoalOverlayUnavailable("invalid_map_image", "Radar PNG cannot be decoded") from exc
                # Preserve the valid, unmodified radar picture even if the
                # optional annotation cannot be rendered from its geometry.
                _atomic_write(Path(description["source_image_path"]), source_png)
                overlay_receipt = dict(record["receipt"])
                if not overlay_receipt.get("map_session_id"):
                    overlay_receipt["map_session_id"] = record["map_session_id"]
                overlay_receipt.setdefault("goal_id", record["command_id"])
                arguments = dict(record["target"])
                arguments["archive_kind"] = record["kind"]
                if arguments.get("has_yaw") and isinstance(arguments.get("yaw"), (int, float)):
                    arguments["yaw_deg"] = math.degrees(arguments["yaw"])
                annotated_png, details = render_goal_overlay(source_png, metadata, arguments, overlay_receipt)
                record["overlay"] = details
                _atomic_write(Path(description["image_path"]), annotated_png)
        except Exception as exc:
            status = "error"
            error = exc.code if isinstance(exc, GoalOverlayUnavailable) else "archive_render_or_write_failed"
            record["exception"] = type(exc).__name__
        description.update(status=status)
        if error:
            description["error"] = error
        record.update(archive=description, completed_ns=time.time_ns())
        try:
            _atomic_write(Path(description["record_path"]), json.dumps(
                record, ensure_ascii=False, allow_nan=False, indent=2).encode("utf-8"))
        except Exception as exc:
            description.update(status="error", error="archive_record_write_failed", exception=type(exc).__name__)
        with self._condition:
            job["description"] = description
            # Completed commands need only their small lookup/dedup receipt;
            # do not retain every snapshot metadata copy for the bridge life.
            job.pop("record", None)
            self._condition.notify_all()
