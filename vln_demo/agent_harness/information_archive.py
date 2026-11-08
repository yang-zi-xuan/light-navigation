"""Bounded asynchronous archives of exact camera and phone map images.

Only the worker decodes images or touches disk. An archive error is metadata,
never a failed observation or an instruction to retry a sensor or motion tool.
This module also runs in the persistent Python 3.8 ROS bridge.
"""
import base64
import copy
from collections import OrderedDict, deque
from datetime import datetime, timezone
import hashlib
import io
import json
from pathlib import Path
import threading
import time

from PIL import Image

from .archive_directories import task_directories
from .lidar_goal_archive import _atomic_write, _safe_name, default_archive_dir


SOURCES = frozenset({"phone", "phone_hd", "pocket3", "pocket3_hd", "pocket4", "pocket4_hd",
                     "route_map", "route_screen", "map_fused"})
FORMATS = {"image/png": ("PNG", ".png"), "image/jpeg": ("JPEG", ".jpg")}


class InformationArchive:
    def __init__(self, root=None, max_jobs=32, max_bytes=64 * 1024 * 1024, max_completed=256):
        for name, value in (("max_jobs", max_jobs), ("max_bytes", max_bytes), ("max_completed", max_completed)):
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError(name + " must be a positive integer")
        self.root = Path(root if root is not None else default_archive_dir()).expanduser().absolute()
        self._directories = task_directories(self.root)
        self.max_jobs, self.max_bytes, self.max_completed = max_jobs, max_bytes, max_completed
        self._condition = threading.Condition()
        self._pending = deque()
        self._jobs = {}
        self._completed = OrderedDict()
        self._active_count = 0
        self._active_bytes = 0
        self._closed = False
        self._worker = threading.Thread(target=self._run, name="information-archive", daemon=True)
        self._worker.start()

    @staticmethod
    def _error(error, observation_id=None, status="error"):
        return {"status": status, "error": error, "observation_id": observation_id}

    def enqueue(self, payload):
        """Admit a bounded job without image decoding, filesystem I/O or waiting."""
        observation_id = payload.get("observation_id") if isinstance(payload, dict) else None
        try:
            if not isinstance(observation_id, str) or not observation_id or len(observation_id) > 256:
                return self._error("invalid_observation_id")
            with self._condition:
                existing = self._jobs.get(observation_id)
                if existing is not None:
                    return copy.deepcopy(existing["description"])
                if self._closed:
                    return self._error("archive_closed", observation_id)
            task_id = payload.get("task_id")
            if not isinstance(task_id, str) or not task_id or len(task_id) > 4096:
                return self._error("invalid_task_id", observation_id)
            if payload.get("tool") not in {"robot_observe", "robot_camera", "set_phone_navigation_view"}:
                return self._error("unsupported_information_tool", observation_id)
            if not isinstance(payload.get("arguments"), dict) or not isinstance(payload.get("result"), dict):
                return self._error("invalid_information_metadata", observation_id)
            for key in ("requested_ns", "returned_ns"):
                stamp = payload.get(key)
                if isinstance(stamp, bool) or not isinstance(stamp, int) or stamp <= 0:
                    return self._error("invalid_request_timestamp", observation_id)
            if payload["returned_ns"] < payload["requested_ns"]:
                return self._error("invalid_request_timestamp", observation_id)
            frames = payload.get("images")
            if not isinstance(frames, list) or not 1 <= len(frames) <= 8:
                return self._error("invalid_information_images", observation_id)
            # Never retain disabled raw grids or retired renderer images from an older client.
            # Keep useful phone/fused frames in the same request unchanged.
            frames = [frame for frame in frames
                      if not (isinstance(frame, dict) and frame.get("source") in {"map_overview", "map_local", "map_grid"})]
            if not frames:
                return {"status": "skipped", "reason": "retired_map_not_archived",
                        "observation_id": observation_id}
            payload = {**payload, "images": frames}
            full_sources = payload.get("full_source_images", [])
            if not isinstance(full_sources, list) or len(full_sources) > 8:
                return self._error("invalid_full_source_images", observation_id)
            metadata = {key: value for key, value in payload.items() if key not in {"images", "full_source_images"}}
            metadata_size = len(json.dumps(metadata, ensure_ascii=False, allow_nan=False).encode("utf-8"))
            if metadata_size > 1024 * 1024:
                return self._error("archive_metadata_too_large", observation_id, "dropped")
            size = metadata_size
            indices = set()
            for frame in frames:
                if (not isinstance(frame, dict) or frame.get("source") not in SOURCES or
                        frame.get("mime_type") not in FORMATS or not isinstance(frame.get("data"), str)):
                    return self._error("invalid_information_image", observation_id)
                index = frame.get("image_index")
                if isinstance(index, bool) or not isinstance(index, int) or index < 0 or index in indices:
                    return self._error("invalid_information_image_index", observation_id)
                indices.add(index)
                size += len(frame["data"])  # Base64 strings are immutable; no decoded copy on this lane.
            map_indices = {frame["image_index"] for frame in frames if frame["source"] == "map_fused"}
            full_indices = set()
            for full in full_sources:
                if (not isinstance(full, dict) or full.get("source") != "map_fused"
                        or isinstance(full.get("image_index"), bool)
                        or full.get("image_index") not in map_indices
                        or full.get("image_index") in full_indices
                        or full.get("status") not in {"available", "error"}):
                    return self._error("invalid_full_source_image", observation_id)
                full_indices.add(full["image_index"])
                if full["status"] == "available":
                    if (not isinstance(full.get("data"), str) or full.get("mime_type") != "image/png"
                            or not isinstance(full.get("geometry"), dict)
                            or not isinstance(full.get("source_snapshot_id"), str)
                            or not isinstance(full.get("map_session_id"), str)):
                        return self._error("invalid_full_source_image", observation_id)
                    size += len(full["data"])
                size += len(json.dumps({key: item for key, item in full.items() if key != "data"},
                                       ensure_ascii=False, allow_nan=False).encode("utf-8"))
            stamp = payload["returned_ns"]
            date = datetime.fromtimestamp(stamp // 1000000000, timezone.utc).strftime("%Y%m%dT%H%M%S")
            basename = "{}.{:09d}Z_{}".format(date, stamp % 1000000000, _safe_name(observation_id))
            directory = self._directories.directory_for(task_id) / "提取信息"
            descriptions = [{"source": frame["source"], "image_index": frame["image_index"],
                             "mime_type": frame["mime_type"], "status": "queued",
                             "path": str(directory / (basename + "_{:02d}_{}".format(
                                 frame["image_index"], frame["source"]) + FORMATS[frame["mime_type"]][1]))}
                            for frame in frames]
            description = {"status": "queued", "observation_id": observation_id, "task_id": task_id,
                           "directory": str(directory), "record_path": str(directory / (basename + ".json")),
                           "images": descriptions}
            if full_sources:
                description["full_source_images"] = [
                    {**{key: item for key, item in full.items() if key not in {"data", "status", "geometry", "view_geometry"}},
                     "status": "queued" if full["status"] == "available" else "error",
                     "path": str(directory / (basename + "_{:02d}_map_fused_full.png".format(full["image_index"])))}
                    for full in full_sources]
            # Snapshot small metadata and containers. Base64 str values remain shared immutable data.
            job = {"payload": copy.deepcopy(payload), "description": description, "size": size,
                   "enqueued_ns": time.time_ns()}
            with self._condition:
                existing = self._jobs.get(observation_id)
                if existing is not None:
                    return copy.deepcopy(existing["description"])
                if self._closed:
                    return self._error("archive_closed", observation_id)
                if self._active_count >= self.max_jobs or self._active_bytes + size > self.max_bytes:
                    return self._error("archive_queue_full", observation_id, "dropped")
                self._jobs[observation_id] = job
                self._pending.append(job)
                self._active_count += 1
                self._active_bytes += size
                self._condition.notify_all()
                return copy.deepcopy(description)
        except Exception as exc:
            result = self._error("archive_enqueue_failed", observation_id)
            result["exception"] = type(exc).__name__
            return result

    def lookup(self, observation_id):
        with self._condition:
            job = self._jobs.get(observation_id)
            return copy.deepcopy(job["description"]) if job is not None else None

    def close(self):
        """Drain queued jobs when possible, but never indefinitely block shutdown."""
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
            try:
                description = self._save(job)
            except Exception as exc:
                # Even an unexpected renderer/storage error cannot kill this worker.
                description = copy.deepcopy(job["description"])
                description.update(status="error", error="archive_worker_failed", exception=type(exc).__name__)
            with self._condition:
                observation_id = job["payload"]["observation_id"]
                job["description"] = description
                self._active_count -= 1
                self._active_bytes -= job.pop("size")
                job.pop("payload")
                self._completed[observation_id] = None
                while len(self._completed) > self.max_completed:
                    expired, _ = self._completed.popitem(last=False)
                    self._jobs.pop(expired, None)
                self._condition.notify_all()

    def _save(self, job):
        payload = job["payload"]
        description = copy.deepcopy(job["description"])
        try:
            self._directories.persist(payload["task_id"], _atomic_write)
        except Exception as exc:
            description.update(status="error", error="archive_record_write_failed", exception=type(exc).__name__)
            return description
        record = {"version": 2, "kind": "information", "observation_id": payload["observation_id"],
                  "task_id": payload["task_id"], "owner_id": payload.get("owner_id"),
                  "tool": payload["tool"], "arguments": payload["arguments"], "result": payload["result"],
                  "requested_ns": payload["requested_ns"], "returned_ns": payload["returned_ns"],
                  "enqueued_ns": job["enqueued_ns"],
                  "timestamp_semantics": "Request/archive times are not sensor capture times; original capture metadata remains in result.",
                  "images": description["images"]}
        failed = False
        for frame, details in zip(payload["images"], description["images"]):
            try:
                raw = base64.b64decode(frame["data"], validate=True)
                with Image.open(io.BytesIO(raw)) as image:
                    if image.format != FORMATS[frame["mime_type"]][0]:
                        raise ValueError("image format differs from declared MIME type")
                    details.update(width=image.width, height=image.height)
                    image.verify()
                _atomic_write(Path(details["path"]), raw)
                details.update(status="saved", byte_count=len(raw), sha256=hashlib.sha256(raw).hexdigest())
            except Exception as exc:
                failed = True
                details.update(status="error", error="archive_image_write_failed", exception=type(exc).__name__)
        full_failed = False
        full_descriptions = description.get("full_source_images", [])
        for frame, details in zip(payload.get("full_source_images", []), full_descriptions):
            if frame["status"] == "error":
                full_failed = True
                continue
            try:
                raw = base64.b64decode(frame["data"], validate=True)
                with Image.open(io.BytesIO(raw)) as image:
                    if image.format != "PNG":
                        raise ValueError("full map source must be PNG")
                    details.update(width=image.width, height=image.height)
                    image.verify()
                _atomic_write(Path(details["path"]), raw)
                details.update(status="saved", byte_count=len(raw), sha256=hashlib.sha256(raw).hexdigest())
            except Exception as exc:
                full_failed = True
                details.update(status="error", error="full_source_image_write_failed", exception=type(exc).__name__)
        if full_descriptions:
            record["full_source_images"] = [
                {**details, **{key: frame[key] for key in ("geometry", "view_geometry") if key in frame}}
                for frame, details in zip(payload["full_source_images"], full_descriptions)]
        description["status"] = "error" if failed else "partial" if full_failed else "saved"
        if failed:
            description["error"] = "one_or_more_images_failed"
        elif full_failed:
            description["error"] = "one_or_more_full_sources_failed"
        record.update(archive=description, completed_ns=time.time_ns())
        try:
            _atomic_write(Path(description["record_path"]), json.dumps(
                record, ensure_ascii=False, allow_nan=False, indent=2).encode("utf-8"))
        except Exception as exc:
            description.update(status="error", error="archive_record_write_failed", exception=type(exc).__name__)
        return description
