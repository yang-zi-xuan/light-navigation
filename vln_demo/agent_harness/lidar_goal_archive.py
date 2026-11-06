"""Archive dispatched targets on the exact fused map image used for a decision.

This observer never publishes motion. Its callback and enqueue methods perform
no filesystem work, and failures remain archive metadata rather than command
failures. Python 3.8 is supported by the persistent ROS bridge.
"""
import base64
import copy
from collections import OrderedDict, deque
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
from .lidar_goal_trace import GoalOverlayUnavailable, render_goal_overlay, snapshot_start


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


def requires_full_source(geometry):
    """New adaptive views carry an explicit source-image retention contract."""
    return isinstance(geometry, dict) and isinstance(geometry.get("view_transform"), dict)


def _metadata_subset(expected, original):
    """Client geometry omits archival details but must agree on every field."""
    if isinstance(expected, dict):
        return isinstance(original, dict) and all(
            key in original and _metadata_subset(value, original[key]) for key, value in expected.items())
    return expected == original


def _snapshot_full_image(snapshot, snapshot_id, map_session_id, model_image=None, model_geometry=None):
    """Resolve a full PNG only from the requested immutable observed snapshot."""
    result = {"source_snapshot_id": snapshot_id, "map_session_id": map_session_id}
    if (not isinstance(snapshot_id, str) or not snapshot_id
            or not isinstance(map_session_id, str) or not map_session_id):
        return dict(result, status="error", error="full_source_missing_identity")
    if snapshot is None:
        return dict(result, status="error", error="full_source_snapshot_unavailable")
    if snapshot.get("snapshot_id") != snapshot_id or snapshot.get("map_session_id") != map_session_id:
        return dict(result, status="error", error="full_source_map_session_mismatch")
    images, views = snapshot.get("images", {}), snapshot.get("views", {})
    if not isinstance(images, dict) or not isinstance(views, dict):
        return dict(result, status="error", error="full_source_snapshot_invalid")
    if model_image is not None and images.get("fused") != model_image:
        return dict(result, status="error", error="full_source_model_image_mismatch")
    if model_geometry is not None and not _metadata_subset(model_geometry, views.get("fused")):
        return dict(result, status="error", error="full_source_geometry_mismatch")
    encoded, geometry = images.get("fused_full"), views.get("fused_full")
    if not isinstance(encoded, str) or not encoded or not isinstance(geometry, dict):
        if requires_full_source(views.get("fused")):
            return dict(result, status="error", error="full_source_image_unavailable")
        return dict(result, status="not_required", reason="legacy_snapshot_without_full_source")
    return dict(result, status="available", data=encoded, mime_type="image/png",
                geometry=copy.deepcopy(geometry), view_geometry=copy.deepcopy(views.get("fused")))


class LidarGoalArchive:
    def __init__(self, root=None):
        self.root = Path(root if root is not None else default_archive_dir()).expanduser().absolute()
        self._directories = task_directories(self.root)
        self._condition = threading.Condition()
        self._jobs = {}
        self._pending = deque()
        self._snapshots = OrderedDict()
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
                           "full_source_image_path": str(directory / (basename + "_full.png")),
                           "image_path": str(directory / (basename + "_target.png"))}
            source_snapshot_id = context.get("source_snapshot_id")
            record = {"version": 4, "command_id": command_id, "task_id": str(task_id),
                      "request_id": str(request_id), "tool": context.get("tool"), "kind": kind,
                      "source_snapshot_id": source_snapshot_id,
                      "submitted_ns": submitted_ns, "enqueued_ns": time.time_ns(),
                      "map_session_id": map_session_id, "payload": copy.deepcopy(payload),
                      "receipt": copy.deepcopy(receipt),
                      "target": {key: copy.deepcopy(payload[key]) for key in
                                 ("x", "y", "has_yaw", "yaw", "waypoint_id", "before_id", "clear_intermediates")
                                 if key in payload}}
            error = ("invalid_submitted_timestamp" if not valid_stamp else
                     "missing_map_session" if not isinstance(map_session_id, str) or not map_session_id else
                     "missing_source_snapshot" if not isinstance(source_snapshot_id, str) or not source_snapshot_id else None)
            with self._condition:
                old = self._jobs.get(command_id)
                if old is not None:
                    return dict(old["description"])
                if self._closed:
                    return {"status": "error", "error": "archive_closed", "command_id": command_id}
                # Capture the already observed frame now. A later fused frame must
                # never replace the one on which the model based this command.
                snapshot = self._snapshots.get(source_snapshot_id) if not error else None
                if not error:
                    error = ("source_snapshot_unavailable" if snapshot is None else
                             "map_session_changed" if snapshot.get("map_session_id") != map_session_id else None)
                job = {"record": record, "description": description,
                       "snapshot": snapshot if not error else None, "error": error}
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
        if (not isinstance(snapshot, dict) or not isinstance(snapshot.get("snapshot_id"), str)
                or not snapshot["snapshot_id"]):
            return
        with self._condition:
            if not self._closed:
                identifier = snapshot["snapshot_id"]
                # Immutable identity: an accidental duplicate cannot change a
                # frame which already has a model-visible observation token.
                if identifier not in self._snapshots:
                    self._snapshots[identifier] = snapshot
                    while len(self._snapshots) > 128:
                        self._snapshots.popitem(last=False)

    def lookup(self, command_id):
        with self._condition:
            job = self._jobs.get(command_id)
            return dict(job["description"]) if job is not None else None

    def snapshot_full_image(self, snapshot_id, map_session_id, *, model_image=None, model_geometry=None):
        """Read cached source pixels for archival only, without a new sensor read.

        Cache expiry is explicit. Never substitute the most recent snapshot.
        Returned metadata is copied; the base64 PNG is an immutable string.
        """
        with self._condition:
            snapshot = self._snapshots.get(snapshot_id) if isinstance(snapshot_id, str) else None
        return _snapshot_full_image(snapshot, snapshot_id, map_session_id, model_image, model_geometry)

    def close(self):
        """Wake pending waits and bound shutdown even if filesystem I/O stalls."""
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        if threading.current_thread() is not self._worker:
            self._worker.join(timeout=1.0)

    def _run(self):
        while True:
            with self._condition:
                while not self._pending and not self._closed:
                    self._condition.wait()
                if not self._pending:
                    return
                job = self._pending.popleft()
            self._save(job, job.pop("snapshot"), job.pop("error"))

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
                view = "fused"
                if not isinstance(images, dict) or not images.get(view):
                    raise GoalOverlayUnavailable("fused_image_unavailable", "No original fused PNG in the observed snapshot; disabled grids are not a fallback")
                metadata = copy.deepcopy({key: value for key, value in snapshot.items() if key != "images"})
                metadata["view"] = view
                record["snapshot"] = metadata
                record["decision_start"] = snapshot_start(metadata)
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
                full_source = _snapshot_full_image(snapshot, metadata.get("snapshot_id"),
                                                   metadata.get("map_session_id"))
                full_status = {key: value for key, value in full_source.items() if key not in {"data", "view_geometry"}}
                record["full_source_image"] = full_status
                if full_source["status"] == "available":
                    try:
                        full_png = base64.b64decode(full_source["data"], validate=True)
                        with Image.open(io.BytesIO(full_png)) as source:
                            if source.format != "PNG":
                                raise ValueError("full radar source must be PNG")
                            full_status.update(width=source.width, height=source.height)
                            source.verify()
                        _atomic_write(Path(description["full_source_image_path"]), full_png)
                        full_status.update(status="saved", path=description["full_source_image_path"],
                                           byte_count=len(full_png), sha256=hashlib.sha256(full_png).hexdigest())
                    except Exception as exc:
                        full_status.update(status="error", error="full_source_image_write_failed",
                                           exception=type(exc).__name__)
                if full_status["status"] == "error":
                    status, error = "partial", full_status["error"]
                description["full_source_image_status"] = full_status["status"]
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
                record["decision_start"] = copy.deepcopy(details["decision_start"])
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
