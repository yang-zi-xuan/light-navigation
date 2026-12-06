"""LightNav HTTPS client and the frame-to-trajectory handoff."""

from __future__ import annotations

import base64
from collections import OrderedDict
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
import gzip
import hashlib
from http.client import HTTPException, HTTPSConnection, RemoteDisconnected
import json
import math
import os
from pathlib import Path
import ssl
import threading
import time
from typing import Callable, Optional
from urllib.error import HTTPError
from urllib.parse import urlsplit
import uuid

from .decision_journal import safe_emit, safe_emit_with_images


HORIZON = 10
MAX_REQUEST_BYTES = 64 * 1024 * 1024
MODEL_NAME = "lightnav-0.5"
_CLOSED_CONNECTION = (
    RemoteDisconnected, BrokenPipeError, ConnectionAbortedError, ConnectionResetError, ssl.SSLEOFError,
)
_CANCEL_REASONS = {
    "different_session_active", "invalid_session", "invalid_tracker_cancel_reply",
    "lightnav_tracker_cancel_unavailable", "lightnav_tracker_cancel_timeout",
    "lightnav_tracker_cancel_failed", "tracker_unavailable", "stop_unconfirmed",
}
_PREDICTION_VALIDATION_ERRORS = {
    "invalid LightNav timing or stop field",
    "LightNav must return ten waypoints",
    "invalid LightNav waypoint",
}


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Prediction:
    waypoints: tuple[Pose2D, ...]
    waypoint_dt_s: float
    stop: bool
    response_metadata: Optional[dict] = field(default=None, compare=False, repr=False)

    @classmethod
    def from_response(cls, value):
        choice = value["choices"][0]
        data = json.loads(choice["message"]["content"])
        metadata = {key: value[key] for key in ("id", "model", "created") if type(value.get(key)) in (str, int)}
        if isinstance(choice.get("finish_reason"), str):
            metadata["finish_reason"] = choice["finish_reason"]
        usage = value.get("usage")
        if isinstance(usage, dict):
            metadata["usage"] = {key: usage[key] for key in ("prompt_tokens", "completion_tokens", "total_tokens")
                                 if type(usage.get(key)) is int}
        return cls.from_actions(data["waypoints"], data["waypoint_dt_s"], data["stop"],
                                response_metadata=metadata)

    @classmethod
    def from_actions(cls, waypoints, waypoint_dt_s, stop, *, response_metadata=None):
        if not _number(waypoint_dt_s) or waypoint_dt_s <= 0 or type(stop) is not bool:
            raise ValueError("invalid LightNav timing or stop field")
        if not isinstance(waypoints, (list, tuple)) or len(waypoints) != HORIZON:
            raise ValueError("LightNav must return ten waypoints")
        for point in waypoints:
            if not isinstance(point, (list, tuple)) or len(point) != 3 or not all(_number(item) for item in point):
                raise ValueError("invalid LightNav waypoint")
        return cls(tuple(Pose2D(*point) for point in waypoints), float(waypoint_dt_s), stop, response_metadata)


def _number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _waypoint_rows(prediction):
    return [[point.x, point.y, point.yaw] for point in prediction.waypoints]


def _cancel_log_reason(reply):
    reason = reply.get("reason")
    return reason if isinstance(reason, str) and reason in _CANCEL_REASONS else "stop_unconfirmed"


def _failure_log_details(failure):
    cause = failure.__cause__ or failure
    details = {"error_type": type(cause).__name__}
    if isinstance(cause, HTTPError) and type(cause.code) is int and 100 <= cause.code <= 599:
        details["http_status"] = cause.code
    elif isinstance(cause, json.JSONDecodeError):
        details["json_error_position"] = {"line": cause.lineno, "column": cause.colno, "offset": cause.pos}
    elif isinstance(cause, ValueError) and str(cause) in _PREDICTION_VALIDATION_ERRORS:
        details["validation_error"] = str(cause)
    return details


class LightNavClient:
    def __init__(self, *, url=None, api_key_file=None, ca_file=None, timeout=6.0):
        self.url = (url or os.getenv("LIGHTNAV_BASE_URL", "https://lightnav-renlab.local:8051/v1")).rstrip("/")
        self.api_key_file = Path(api_key_file or os.getenv(
            "LIGHTNAV_API_KEY_FILE", "/lightnav-assets/runtime/lan/api-key"))
        self.ca_file = Path(ca_file or os.getenv(
            "LIGHTNAV_CA_FILE", "/lightnav-assets/runtime/lan-ca.pem"))
        self.timeout = timeout
        self._gzip_requests = os.getenv("LIGHTNAV_GZIP_REQUESTS") == "1"
        self._context = None
        self._connection = None
        self._connection_lock = threading.Lock()

    def _disconnect(self):
        if self._connection is not None:
            self._connection.close()
            self._connection = None

    def close(self):
        with self._connection_lock:
            self._disconnect()

    def _request(self, address, body, headers, *, retry_reused):
        target = address.path + "/chat/completions"
        origin = (address.hostname, address.port)
        if self._connection is not None and (self._connection.host, self._connection.port) != (
            origin[0], origin[1] or HTTPSConnection.default_port
        ):
            self._disconnect()
        for attempt in range(2):
            if self._connection is None:
                if self._context is None:
                    self._context = ssl.create_default_context(cafile=str(self.ca_file))
                self._connection = HTTPSConnection(*origin, timeout=self.timeout, context=self._context)
            connection = self._connection
            reused_socket = connection.sock is not None
            try:
                connection.request("POST", target, body=body, headers=headers)
                response = connection.getresponse()
                break
            except _CLOSED_CONNECTION:
                self._disconnect()
                if not retry_reused or not reused_socket or attempt:
                    raise

        with response:
            if not 200 <= response.status < 300:
                raise HTTPError(address.geturl() + "/chat/completions", response.status, response.reason,
                                response.headers, None)
            return json.load(response)

    def predict(self, instruction, frames, *, retry_reused=True):
        if not 1 <= len(frames) <= 64:
            raise ValueError("invalid frame count")
        content = [{"type": "text", "text": instruction}]
        for frame in frames:
            encoded = base64.b64encode(frame).decode("ascii")
            content.append({"type": "image_url", "image_url": {"url": "data:image/jpeg;base64," + encoded}})
        body = json.dumps({
            "model": MODEL_NAME,
            "messages": [{"role": "user", "content": content}],
            "stream": False,
            "response_format": {"type": "json_object"},
        }, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        if len(body) > MAX_REQUEST_BYTES:
            raise ValueError("LightNav request exceeds 64 MiB")
        address = urlsplit(self.url)
        if address.scheme != "https" or not address.hostname or address.username is not None:
            raise ValueError("LightNav URL must use HTTPS without embedded credentials")
        if address.query or address.fragment:
            raise ValueError("LightNav URL must not contain a query or fragment")
        key = self.api_key_file.read_text(encoding="utf-8").strip()
        if not key:
            raise ValueError("LightNav API key is empty")
        headers = {"Authorization": "Bearer " + key, "Content-Type": "application/json"}
        if self._gzip_requests:
            body = gzip.compress(body, compresslevel=1, mtime=0)
            headers["Content-Encoding"] = "gzip"
        with self._connection_lock:
            try:
                value = self._request(address, body, headers, retry_reused=retry_reused)
            except HTTPError as error:
                self._disconnect()
                raise RuntimeError(f"LightNav HTTP {error.code}") from error
            except (OSError, HTTPException) as error:
                self._disconnect()
                raise RuntimeError(f"LightNav connection failed: {error}") from error
        return Prediction.from_response(value)


@dataclass(frozen=True)
class LightNavTrajectory:
    request_id: str
    sequence: int
    stamp_ns: int
    waypoints: tuple[Pose2D, ...]
    waypoint_dt_s: float
    archive_context: dict = field(default_factory=dict, compare=False, repr=False)
    attempt_id: Optional[str] = field(default=None, compare=False)
    observation_capture_stamp_ns: int = 0
    turn_angle_rad: float = 0.0
    one_shot: bool = False


@dataclass(frozen=True)
class ViewPose:
    capture_stamp_ns: int
    body_yaw_deg: float
    body_pitch_deg: float
    calibrated: bool
    stamp_basis: str

    @classmethod
    def from_payload(cls, value, capture_stamp_ns):
        if value is None:
            return None
        if not isinstance(value, dict):
            raise ValueError("invalid_view_pose")
        stamp, yaw, pitch = (value.get(key) for key in ("capture_stamp_ns", "body_yaw_deg", "body_pitch_deg"))
        calibrated, basis = value.get("calibrated"), value.get("stamp_basis")
        if (type(stamp) is not int or stamp != capture_stamp_ns or not _number(yaw)
                or not _number(pitch) or not -90 <= pitch <= 90 or type(calibrated) is not bool
                or not isinstance(basis, str) or not 0 < len(basis) <= 64):
            raise ValueError("invalid_view_pose")
        return cls(stamp, math.remainder(yaw, 360.0), float(pitch), calibrated, basis)

    def body_prediction(self, prediction):
        # The single camera view defines a virtual forward direction at the base origin.
        # Stop cancels the path and keeps the provider's zero waypoints intact.
        if prediction.stop:
            return prediction
        heading = math.radians(self.body_yaw_deg)
        cosine, sine = math.cos(heading), math.sin(heading)
        waypoints = tuple(
            Pose2D(cosine * point.x - sine * point.y, sine * point.x + cosine * point.y,
                   math.remainder(point.yaw + heading, math.tau))
            for point in prediction.waypoints
        )
        return replace(prediction, waypoints=waypoints)


@dataclass(frozen=True)
class LightNavFrame:
    source: str
    stamp_ns: int
    jpeg: bytes
    capture_stamp_ns: Optional[int]
    frame_id: Optional[str] = None
    view_pose: Optional[ViewPose] = None

    @property
    def is_pocket(self):
        return self.source.startswith("pocket")

    @classmethod
    def from_image(cls, source, stamp_ns, jpeg, capture_stamp_ns, *, frame_id=None, view_pose=None):
        if (not isinstance(source, str) or not source or type(stamp_ns) is not int or stamp_ns <= 0
                or not isinstance(jpeg, (bytes, bytearray, memoryview)) or not jpeg):
            return None
        if type(capture_stamp_ns) is not int or capture_stamp_ns <= 0:
            capture_stamp_ns = None
        return cls(source, stamp_ns, bytes(jpeg), capture_stamp_ns, frame_id, view_pose)


@dataclass(frozen=True)
class _Task:
    request_id: str
    instruction: str
    first_frames: tuple[LightNavFrame, ...]
    archive_context: dict
    one_shot: bool = False

    @property
    def sources(self):
        return tuple(frame.source for frame in self.first_frames)


class LightNavNavigation:
    """Run one inference at a time and serialize changes sent to the tracker."""

    def __init__(
        self, *, publish: Callable[[LightNavTrajectory], None],
        cancel_tracker: Callable[[], dict], predict: Optional[Callable] = None, journal=None, multiview=None,
    ):
        self._multiview = multiview
        self._multiview_sources = tuple(multiview.sources) if multiview is not None else ()
        self._max_sync_skew_ns = multiview.max_sync_skew_ns if multiview is not None else None
        if multiview is not None and (
                len(self._multiview_sources) < 2
                or any(not isinstance(source, str) or not source for source in self._multiview_sources)
                or len(set(self._multiview_sources)) != len(self._multiview_sources)
                or type(self._max_sync_skew_ns) is not int or self._max_sync_skew_ns < 0):
            raise ValueError("invalid LightNav multiview sources or skew")
        self._latest_frames = {}
        self._observations = OrderedDict()
        self._receipts = OrderedDict()
        self._request_contexts = {}
        self._publish = publish
        self._cancel_tracker = cancel_tracker
        self._http_client = LightNavClient() if predict is None else None
        self._predict = self._http_client.predict if self._http_client is not None else predict
        self._journal = journal
        self._ready = threading.Condition()
        self._motion = threading.Lock()
        self._desired = None
        self._tracking = None
        self._submitted = None
        self._turning_sequence = None
        self._last_turn_sequence = 0
        self._post_turn_capture_ns = 0
        self._manual_blocked = False
        self._manual_canceled = {}
        self._last_sent_stamps = None
        self._inflight = None
        self._prediction_error = None
        self._model_state = "untested"
        self._sequence = 0
        self._closed = False
        self._thread = threading.Thread(target=self._run_inference, name="lightnav-inference", daemon=True)
        self._thread.start()

    def _update_latest_frame(self, frame):
        previous = self._latest_frames.get(frame.source)
        if previous is not None and frame.stamp_ns <= previous.stamp_ns:
            return
        self._latest_frames[frame.source] = frame
        if self._desired is not None and frame.source in self._desired.sources:
            self._ready.notify()

    def add_frame(self, source, stamp_ns, jpeg, capture_stamp_ns=None):
        frame = LightNavFrame.from_image(source, stamp_ns, jpeg, capture_stamp_ns)
        if frame is None:
            return
        with self._ready:
            self._update_latest_frame(frame)

    def bind_observation(self, token, source, stamp_ns, jpeg, capture_stamp_ns=None):
        frame = LightNavFrame.from_image(source, stamp_ns, jpeg, capture_stamp_ns)
        if frame is None:
            return False
        with self._ready:
            self._update_latest_frame(frame)
            self._observations[token] = frame
            self._observations.move_to_end(token)
            if len(self._observations) > 32:
                self._observations.popitem(last=False)
            return True

    def active_sources(self):
        with self._ready:
            return self._desired.sources if self._desired else ()

    def active_source(self):
        sources = self.active_sources()
        return sources[0] if len(sources) == 1 else None

    def _multiview_sync_error(self, frames):
        capture_stamps = tuple(frame.capture_stamp_ns for frame in frames)
        if any(stamp is None for stamp in capture_stamps):
            return "multiview_capture_timestamp_unavailable"
        if max(capture_stamps) - min(capture_stamps) > self._max_sync_skew_ns:
            return "multiview_capture_skew_exceeded"
        return None

    def _selected_rig_frames(self, frames):
        if self._multiview is None:
            return None, "multiview_backend_unavailable"
        by_source = {frame.source: frame for frame in frames}
        if len(by_source) != len(frames) or set(by_source) != set(self._multiview_sources):
            return None, "multiview_source_set_mismatch"
        # The native rig assumes fixed extrinsics throughout an episode. A gimbal
        # may change that geometry even after a frame pose has been measured.
        if any(frame.is_pocket for frame in frames):
            return None, "multiview_moving_camera_unsupported"
        ordered = tuple(by_source[source] for source in self._multiview_sources)
        error = self._multiview_sync_error(ordered)
        return (None, error) if error else (ordered, None)

    def navigate(self, instruction, observation_tokens, *, task_id=None, task_started_at_ns=None,
                 source=None, call_id=None):
        instruction = instruction.strip()
        if not instruction:
            return {"ok": False, "reason": "empty_instruction"}
        if not isinstance(observation_tokens, Sequence) or isinstance(observation_tokens, (str, bytes, bytearray)):
            return {"ok": False, "reason": "invalid_observation_tokens"}
        tokens = tuple(observation_tokens)
        if not tokens or any(not isinstance(token, str) or not token for token in tokens):
            return {"ok": False, "reason": "invalid_observation_tokens"}
        with self._motion, self._ready:
            rejection = self._motion_rejection()
            if rejection:
                return rejection
            frames = tuple(self._observations.get(token) for token in tokens)
            if any(frame is None for frame in frames):
                return {"ok": False, "reason": "camera_observation_unavailable"}
            by_source = {frame.source: frame for frame in frames}
            if len(by_source) != len(frames):
                return {"ok": False, "reason": "duplicate_camera_source"}
            if len(frames) > 1:
                if self._multiview is None:
                    return {"ok": False, "reason": "multiview_backend_unavailable"}
                if by_source.keys() != set(self._multiview_sources):
                    return {"ok": False, "reason": "multiview_source_set_mismatch"}
                frames = tuple(by_source[source] for source in self._multiview_sources)
                sync_error = self._multiview_sync_error(frames)
                if sync_error is not None:
                    return {"ok": False, "reason": sync_error}
            task = _Task(uuid.uuid4().hex, instruction, frames,
                         self._archive_context(task_id, task_started_at_ns, source, call_id))
            return self._set_desired(task)

    @staticmethod
    def _archive_context(task_id=None, task_started_at_ns=None, source=None, call_id=None):
        context = {}
        if isinstance(task_id, str) and task_id and type(task_started_at_ns) is int and task_started_at_ns > 0:
            context.update(task_id=task_id, task_started_at_ns=task_started_at_ns)
        if isinstance(source, str) and source:
            context["source"] = source
        if isinstance(call_id, str) and call_id:
            context["call_id"] = call_id
        return context

    def _motion_rejection(self):
        if self._closed:
            return {"ok": False, "reason": "closed"}
        if self._manual_blocked:
            return {"ok": False, "reason": "manual_control_active"}
        return None

    def _set_desired(self, task):
        if self._desired and (self._tracking is None or self._desired.request_id != self._tracking.request_id):
            self._receipt(self._desired.request_id, "superseded", log_reason="request_replaced",
                          log_generation=self._request_generation(self._desired.request_id))
        self._request_contexts[task.request_id] = task.archive_context
        self._desired = task
        self._last_sent_stamps = None
        self._prediction_error = None
        receipt = self._receipt(task.request_id, "pending")
        self._ready.notify()
        return receipt

    def navigate_selected(self, instruction, frame_id, camera_source, jpeg, capture_stamp_ns,
                          *, view_pose=None, **context):
        frame = LightNavFrame.from_image(camera_source, capture_stamp_ns, jpeg, capture_stamp_ns,
                                         frame_id=frame_id, view_pose=view_pose)
        if frame is None:
            return {"ok": False, "reason": "navigation_image_unavailable"}
        return self.navigate_selected_frames(instruction, (frame,), **context)

    def navigate_selected_frames(self, instruction, frames, **context):
        if not isinstance(instruction, str) or not instruction.strip():
            return {"ok": False, "reason": "empty_instruction"}
        frames = tuple(frames)
        if not frames:
            return {"ok": False, "reason": "navigation_image_unavailable"}
        if len(frames) > 1:
            frames, error = self._selected_rig_frames(frames)
            if error:
                return {"ok": False, "reason": error, "select_one_frame": True}
        elif frames[0].is_pocket:
            pose = frames[0].view_pose
            if pose is None or pose.capture_stamp_ns != frames[0].capture_stamp_ns or not pose.calibrated:
                return {"ok": False, "reason": "pocket_navigation_pose_uncalibrated"}
        with self._motion, self._ready:
            rejection = self._motion_rejection()
            if rejection:
                return rejection
            if self._turning_sequence is not None or not self._is_fresh_after_turn(self._oldest_capture(frames)):
                return {"ok": False, "reason": "awaiting_post_turn_frame",
                        "turn_completed_stamp_ns": self._post_turn_capture_ns}
            archive_context = self._archive_context(**context)
            if len(frames) == 1:
                archive_context.update(frame_id=frames[0].frame_id,
                                       image_sha256=hashlib.sha256(frames[0].jpeg).hexdigest())
            else:
                archive_context.update(frame_ids=[frame.frame_id for frame in frames],
                                       image_sha256s=[hashlib.sha256(frame.jpeg).hexdigest() for frame in frames])
            task = _Task(uuid.uuid4().hex, instruction.strip(), frames, archive_context, one_shot=True)
            return self._set_desired(task)

    @staticmethod
    def _prediction_in_body(prediction, frames):
        if len(frames) != 1 or not frames[0].is_pocket:
            return prediction
        frame = frames[0]
        pose = frame.view_pose
        if pose is not None and pose.capture_stamp_ns == frame.capture_stamp_ns:
            return pose.body_prediction(prediction)
        return None

    def preview_selected(self, instruction, frames, **context):
        """Run only the model. Never enter the motion worker or its request state."""
        if not isinstance(instruction, str) or not instruction.strip() or not frames:
            return {"ok": False, "state": "failed", "reason": "invalid_preview_request",
                    "motion_issued": False, "candidates": []}
        frames = tuple(frames)
        rig_frames, rig_error = self._selected_rig_frames(frames) if len(frames) > 1 else (None, None)
        groups = (rig_frames,) if rig_frames is not None else tuple((frame,) for frame in frames)
        mode = "multiview" if rig_frames else "independent" if len(frames) > 1 else "single_view"
        # Preview gets its own connection and does not hold the motion client's lock.
        client = LightNavClient() if self._http_client is not None else None
        predict = client.predict if client is not None else self._predict
        candidates = []
        try:
            for group in groups:
                candidates.append(self._preview_candidate(instruction.strip(), group, predict, context))
        finally:
            if client is not None:
                client.close()
        ok = any(candidate["ok"] for candidate in candidates)
        result = {"ok": ok, "state": "preview_completed" if ok else "failed", "mode": mode,
                  "motion_issued": False, "candidates": candidates}
        if not ok:
            result["reason"] = "prediction_failed"
        if rig_error:
            result["warning"] = rig_error
        return result

    def _preview_candidate(self, instruction, frames, predict, context):
        images = tuple(frame.jpeg for frame in frames)
        candidate = {"mode": "single_view" if len(frames) == 1 else "multiview",
                     "frame_ids": [frame.frame_id for frame in frames],
                     "camera_sources": [frame.source for frame in frames],
                     "capture_stamps_ns": [frame.capture_stamp_ns for frame in frames]}
        if len(frames) == 1:
            frame = frames[0]
            candidate.update(frame_id=frame.frame_id, camera_source=frame.source)
            if frame.view_pose is not None:
                pose = frame.view_pose
                candidate["view_pose"] = {
                    "body_yaw_deg": pose.body_yaw_deg, "body_pitch_deg": pose.body_pitch_deg,
                    "calibrated": pose.calibrated, "stamp_basis": pose.stamp_basis,
                    "capture_stamp_ns": pose.capture_stamp_ns,
                }
        started = time.monotonic()
        try:
            infer = self._multiview.predict if len(frames) > 1 else predict
            raw = infer(instruction, images)
            body = self._prediction_in_body(raw, frames)
        except Exception as failure:
            candidate.update(ok=False, reason="prediction_failed", **_failure_log_details(failure))
        else:
            candidate.update(ok=True, raw_waypoints=_waypoint_rows(raw),
                             body_waypoints=_waypoint_rows(body) if body is not None else None,
                             waypoint_frame="g1_base_link" if body is not None else None,
                             waypoint_dt_s=raw.waypoint_dt_s, stop=raw.stop)
            candidate["waypoints"] = candidate["body_waypoints"]
            if body is None:
                candidate["warning"] = "pocket_capture_pose_unavailable"
            elif len(frames) == 1 and frames[0].is_pocket and not frames[0].view_pose.calibrated:
                candidate["warning"] = "pocket_navigation_pose_uncalibrated"
        candidate["elapsed_ms"] = (time.monotonic() - started) * 1000
        safe_emit_with_images(self._journal, "lightnav.preview.finished", images,
                              **self._archive_context(**context), archive_model="lightnav", instruction=instruction,
                              attempt_id=uuid.uuid4().hex, image_sources=candidate["camera_sources"],
                              motion_issued=False, **candidate)
        return candidate

    def turn(self, angle_deg, **context):
        if (type(angle_deg) not in (int, float) or not -180 <= angle_deg <= 180 or angle_deg == 0):
            return {"ok": False, "reason": "invalid_turn_angle"}
        with self._motion:
            with self._ready:
                rejection = self._motion_rejection()
                if rejection:
                    return rejection
                if self._turning_sequence is not None or any(
                        trajectory and trajectory.turn_angle_rad for trajectory in (self._tracking, self._submitted)):
                    return {"ok": False, "reason": "turn_in_progress"}
                task = _Task(uuid.uuid4().hex, "", (), self._archive_context(**context), one_shot=True)
                self._set_desired(task)
            angle_rad = math.radians(angle_deg)
            self._publish_path(task, time.time_ns(), (), 0.0, turn_angle_rad=angle_rad)
            return self.query(task.request_id)

    def _log_state(self, request_id, state, *, generation=None, reason=None):
        model = "lightnav" if state in {"pending", "predicting", "prediction_failed"} else "ros_bridge"
        safe_emit(self._journal, "lightnav.request.state", request_id=request_id, state=state,
                  generation=generation, reason=reason, archive_model=model,
                  **self._request_contexts.get(request_id, {}))

    def _receipt(self, request_id, state, *, log_generation=None, log_reason=None, **extra):
        receipt = {"ok": True, "request_id": request_id, "state": state, **extra}
        self._receipts[request_id] = receipt
        self._receipts.move_to_end(request_id)
        if len(self._receipts) > 128:
            expired, _ = self._receipts.popitem(last=False)
            self._request_contexts.pop(expired, None)
        self._log_state(request_id, state, generation=extra.get("sequence", log_generation), reason=log_reason)
        return dict(receipt)

    def query(self, request_id):
        with self._ready:
            if request_id not in self._receipts:
                return {"ok": False, "request_id": request_id, "reason": "unknown_request"}
            return dict(self._receipts[request_id])

    def status(self):
        with self._ready:
            sources = self._desired.sources if self._desired else ()
            return {
                "ok": True, "model": MODEL_NAME, "state": "closed" if self._closed else "ready",
                "camera_frames": len(sources) or int(bool(self._latest_frames)), "camera_window_size": 1,
                "camera_source": sources[0] if len(sources) == 1 else None, "camera_sources": list(sources),
                "multiview_available": self._multiview is not None, "multiview_sources": list(self._multiview_sources),
                "multiview_max_sync_skew_ns": self._max_sync_skew_ns,
                "execution_mode": "open_loop",
                "active_request_id": self._desired.request_id if self._desired else None,
                "tracking_request_id": self._tracking.request_id if self._tracking else None,
                "submitted_request_id": self._submitted.request_id if self._submitted else None,
                "turning": self._turning_sequence is not None,
                "last_turn_completed_stamp_ns": self._post_turn_capture_ns,
                "inference_request_id": self._inflight,
                "inference_error": self._prediction_error,
                "model_state": self._model_state,
            }

    def _cancel(self):
        try:
            reply = self._cancel_tracker()
            if isinstance(reply, dict):
                return reply
            return {"stopped": False, "reason": "invalid_tracker_cancel_reply"}
        except Exception as error:
            return {"stopped": False, "reason": f"tracker cancellation failed: {error}"}

    def set_manual_blocked(self, blocked):
        with self._ready:
            if self._manual_blocked != blocked:
                self._manual_blocked = blocked
                self._ready.notify()

    def _active_generations(self):
        affected = {self._desired.request_id: None} if self._desired is not None else {}
        for trajectory in (self._tracking, self._submitted):
            if trajectory is not None:
                affected[trajectory.request_id] = trajectory.sequence
        return affected

    def manual_takeover(self):
        with self._motion:
            with self._ready:
                self._manual_canceled.update(self._active_generations())
                self._desired = self._submitted = self._tracking = None
                self._turning_sequence = None
                self._ready.notify()
            reply = self._cancel()
            stopped = bool(reply.get("stopped"))
            state = "stopped" if stopped else "stop_unconfirmed"
            reason = "manual_takeover" if stopped else reply.get("reason", "stop_unconfirmed")
            with self._ready:
                for request_id, generation in self._manual_canceled.items():
                    current = self._receipts.get(request_id, {})
                    if (current.get("state"), current.get("reason")) != (state, reason):
                        self._receipt(request_id, state, log_generation=generation,
                                      log_reason="manual_takeover" if stopped else _cancel_log_reason(reply),
                                      reason=reason)
                if stopped:
                    self._manual_canceled.clear()
            return {**reply, "ok": stopped}

    def stop(self, reason):
        with self._motion:
            with self._ready:
                affected = self._active_generations()
                self._desired = None
                self._submitted = None
                self._ready.notify()
            reply = self._cancel()
            with self._ready:
                stopped = reply.get("stopped", False)
                stop_reason = "session_closed" if reason == "session_closed" else "operator_stop"
                for request_id, generation in affected.items():
                    self._receipt(request_id, "stopped" if stopped else "stop_unconfirmed",
                                  log_generation=generation,
                                  log_reason=stop_reason if stopped else _cancel_log_reason(reply),
                                  reason=reason if stopped else reply.get("reason", "stop_unconfirmed"))
                if stopped:
                    self._tracking = None
                    self._turning_sequence = None
                    self._ready.notify()
            return {**reply, "ok": stopped}

    def close(self):
        with self._ready:
            if self._closed:
                return
            self._closed = True
            has_task = any(item is not None for item in (self._desired, self._tracking, self._submitted))
            self._ready.notify_all()
        if has_task:
            self.stop("session_closed")
        if threading.current_thread() is not self._thread:
            self._thread.join(timeout=0.2)

    def update_tracker_status(self, status):
        request_id = status.get("request_id")
        sequence = status.get("trajectory_sequence")
        reason = status.get("reason")
        elapsed = reason == "trajectory_elapsed"
        with self._ready:
            capture_floor = status.get("turn_completed_stamp_ns")
            if type(capture_floor) is int and capture_floor > self._post_turn_capture_ns:
                self._post_turn_capture_ns = capture_floor
                self._ready.notify()
            if not request_id or type(sequence) is not int:
                return
            if reason == "lightnav_cancelled" and sequence == self._turning_sequence:
                self._turning_sequence = None
                self._ready.notify()
            receipt = self._receipts.get(request_id, {})
            if reason != "turn_completed" and (receipt.get("state") in {"stopped", "stop_unconfirmed"} or
                                               sequence <= self._last_turn_sequence):
                return
            candidate, tracking = self._submitted, self._tracking
            for trajectory in (candidate, tracking):
                if trajectory and (request_id, sequence) == (trajectory.request_id, trajectory.sequence):
                    self._log_tracker_feedback(trajectory, status)
                    break
            if reason == "turn_completed":
                if type(capture_floor) is int and capture_floor > 0 and sequence > self._last_turn_sequence:
                    self._finish_turn(request_id, sequence)
                return
            if candidate and (request_id, sequence) == (candidate.request_id, candidate.sequence):
                if not status.get("has_path") and not elapsed:
                    return
                if tracking and tracking.request_id != candidate.request_id:
                    self._receipt(tracking.request_id, "superseded", log_generation=tracking.sequence,
                                  log_reason="request_replaced")
                elif tracking:
                    self._log_state(tracking.request_id, "superseded", generation=tracking.sequence,
                                    reason="generation_replaced")
                self._tracking = tracking = candidate
                self._submitted = None
                self._receipt(candidate.request_id, "tracking", sequence=candidate.sequence)
            if status.get("has_path") and status.get("phase") == "turning" and (
                    tracking is None or tracking.sequence <= sequence):
                if self._turning_sequence != sequence:
                    self._turning_sequence = sequence
                    if tracking and tracking.one_shot:
                        self._receipt(request_id, "turning", sequence=sequence)
                    else:
                        self._log_state(request_id, "turning", generation=sequence)
            if elapsed and tracking and (request_id, sequence) == (tracking.request_id, tracking.sequence):
                self._tracking = None
                if self._desired and self._desired.request_id == request_id and tracking.one_shot:
                    self._desired = None
                self._receipt(tracking.request_id, "completed", sequence=tracking.sequence,
                              log_reason="trajectory_elapsed", reason="trajectory_elapsed")

    def _finish_turn(self, request_id, sequence):
        one_shot = any(trajectory and trajectory.sequence == sequence and trajectory.one_shot
                       for trajectory in (self._tracking, self._submitted))
        self._last_turn_sequence = sequence
        if self._turning_sequence is not None and self._turning_sequence <= sequence:
            self._turning_sequence = None
        if self._tracking and self._tracking.sequence <= sequence:
            self._tracking = None
        if self._submitted and self._submitted.observation_capture_stamp_ns <= self._post_turn_capture_ns:
            self._submitted = None
        receipt = self._receipts.get(request_id, {})
        if one_shot and receipt.get("state") not in {"stopped", "stop_unconfirmed"}:
            self._receipt(request_id, "turn_completed", sequence=sequence, reason="turn_completed",
                          log_reason="turn_completed", turn_completed_stamp_ns=self._post_turn_capture_ns)
            if self._desired and self._desired.request_id == request_id:
                self._desired = None
        elif not one_shot:
            self._log_state(request_id, "turn_completed", generation=sequence)
        if (not one_shot and self._desired and self._desired.request_id != request_id and
                receipt.get("state") not in {"stopped", "stop_unconfirmed"}):
            self._receipt(request_id, "superseded", log_generation=sequence, log_reason="request_replaced")
        if self._desired and self._request_generation(self._desired.request_id) is None:
            task = self._desired
            if not task.one_shot:
                self._receipt(task.request_id, "awaiting_post_turn_frame", reason="turn_completed")
            elif not task.first_frames or not self._is_fresh_after_turn(self._oldest_capture(task.first_frames)):
                self._require_new_frame(task)
        self._ready.notify()

    def _require_new_frame(self, task):
        self._receipt(task.request_id, "awaiting_post_turn_frame", reason="turn_completed",
                      turn_completed_stamp_ns=self._post_turn_capture_ns)
        self._desired = None

    def _log_tracker_feedback(self, trajectory, status):
        metrics = {key: status[key] for key in (
            "has_goal", "has_path", "mode", "phase", "reason", "turn_completed_stamp_ns",
            "progress_m", "reference_yaw", "command_vx_m_s",
            "command_vy_m_s", "command_yaw_rad_s", "speed_limit_m_s",
        ) if key in status}
        safe_emit(self._journal, "ros_bridge.tracker.feedback", archive_model="ros_bridge",
                  request_id=trajectory.request_id, attempt_id=trajectory.attempt_id,
                  generation=trajectory.sequence, position_kind="open_loop_reference",
                  reference_frame="g1_base_link", measured_position=status.get("measured_position"),
                  feedback=metrics,
                  **trajectory.archive_context)

    @staticmethod
    def _oldest_capture(frames):
        return min(frame.capture_stamp_ns or 0 for frame in frames)

    def _is_fresh_after_turn(self, capture):
        return not self._post_turn_capture_ns or capture > self._post_turn_capture_ns

    def _pending(self):
        task = self._desired
        if task is None or not task.first_frames or self._manual_blocked or self._turning_sequence is not None:
            return None
        sent = self._last_sent_stamps
        if sent is None and self._is_fresh_after_turn(self._oldest_capture(task.first_frames)):
            return task, task.first_frames
        if task.one_shot:
            return None
        frames = tuple(self._latest_frames[source] for source in task.sources)
        if sent is not None and any(frame.stamp_ns <= stamp for frame, stamp in zip(frames, sent)):
            return None
        if not self._is_fresh_after_turn(self._oldest_capture(frames)):
            return None
        if len(frames) > 1 and self._multiview_sync_error(frames) is not None:
            return None
        return task, frames

    def _run_inference(self):
        try:
            self._worker()
        finally:
            if self._http_client is not None:
                self._http_client.close()

    def _worker(self):
        while True:
            with self._ready:
                self._ready.wait_for(lambda: self._closed or self._pending() is not None)
                if self._closed:
                    return
                task, frames = self._pending()
                self._last_sent_stamps = tuple(frame.stamp_ns for frame in frames)
                self._inflight = task.request_id
                if all(item is None or item.request_id != task.request_id
                       for item in (self._tracking, self._submitted)):
                    self._receipt(task.request_id, "predicting")
            attempt = None
            if self._journal is not None:
                attempt = {
                    **task.archive_context, "archive_model": "lightnav", "request_id": task.request_id,
                    "attempt_id": uuid.uuid4().hex, "model": MODEL_NAME,
                    "camera_source": frames[0].source if len(frames) == 1 else None,
                    "camera_sources": list(task.sources), "image_sources": list(task.sources),
                    "frame_count": len(frames),
                    "frame_stamps_ns": [frame.stamp_ns for frame in frames],
                    "frame_capture_stamps_ns": [frame.capture_stamp_ns for frame in frames],
                    "transport": "https" if len(frames) == 1 else "websocket",
                }
                if task.archive_context.get("task_id"):
                    attempt["instruction"] = task.instruction
                safe_emit(self._journal, "lightnav.inference.started", **attempt)
            started_ns = time.monotonic_ns() if attempt is not None else None
            error = None
            failure_details = None
            raw_prediction = None
            images = tuple(frame.jpeg for frame in frames)
            try:
                if task.one_shot and len(frames) == 1 and self._http_client is not None:
                    # A lost response can precede a successful inference at the provider.
                    raw_prediction = self._http_client.predict(task.instruction, images, retry_reused=False)
                else:
                    predict = self._predict if len(frames) == 1 else self._multiview.predict
                    raw_prediction = predict(task.instruction, images)
                prediction = self._prediction_in_body(raw_prediction, frames) if task.one_shot else raw_prediction
            except Exception as failure:
                prediction = None
                error = str(failure)
                if attempt is not None:
                    failure_details = _failure_log_details(failure)
            elapsed_ms = None if started_ns is None else (time.monotonic_ns() - started_ns) / 1_000_000
            oldest_capture = self._oldest_capture(frames)
            with self._motion:
                with self._ready:
                    self._inflight = None
                    outdated = (self._closed or self._manual_blocked or self._desired != task or
                                self._turning_sequence is not None or not self._is_fresh_after_turn(oldest_capture))
                    if not outdated:
                        self._prediction_error = error
                        self._model_state = "error" if error is not None else "responding"
                if attempt is not None:
                    self._log_prediction(attempt, prediction, failure_details, elapsed_ms, outdated, images,
                                         raw_prediction=raw_prediction)
                if outdated:
                    continue
                if prediction is None:
                    with self._ready:
                        generation = self._request_generation(task.request_id)
                        if generation is None:
                            self._receipt(task.request_id, "prediction_failed", log_reason="prediction_failed",
                                          reason=error)
                            if task.one_shot:
                                self._desired = None
                        else:
                            self._log_state(task.request_id, "prediction_failed", generation=generation,
                                            reason="prediction_failed")
                    continue
                self._commit(task, max(frame.stamp_ns for frame in frames), prediction,
                             attempt_id=attempt["attempt_id"] if attempt else None,
                             capture_stamp_ns=oldest_capture)

    def _log_prediction(self, attempt, prediction, failure_details, elapsed_ms, outdated, images, *, raw_prediction):
        result = failure_details or {}
        if isinstance(prediction, Prediction):
            result.update(waypoints=_waypoint_rows(prediction),
                          waypoint_dt_s=prediction.waypoint_dt_s, stop=prediction.stop,
                          waypoint_frame="g1_base_link", position_kind="model_prediction")
            if raw_prediction is not prediction:
                result["raw_waypoints"] = _waypoint_rows(raw_prediction)
            if prediction.response_metadata:
                result["response_metadata"] = prediction.response_metadata
        safe_emit_with_images(self._journal, "lightnav.inference.finished", images, **attempt, **result,
                              elapsed_ms=elapsed_ms, outcome="error" if prediction is None else "success",
                              outdated=outdated)

    def _request_generation(self, request_id):
        for trajectory in (self._submitted, self._tracking):
            if trajectory is not None and trajectory.request_id == request_id:
                return trajectory.sequence
        return None

    def _commit(self, task, stamp_ns, prediction, *, attempt_id=None, capture_stamp_ns=0):
        if prediction.stop:
            reply = self._cancel()
            with self._ready:
                generation = self._request_generation(task.request_id)
                self._desired = None
                self._submitted = None
                if reply.get("stopped", False):
                    if self._tracking and self._tracking.request_id != task.request_id:
                        self._receipt(self._tracking.request_id, "superseded", log_generation=self._tracking.sequence,
                                      log_reason="model_stop")
                    self._tracking = None
                    self._turning_sequence = None
                    self._receipt(task.request_id, "stopped", log_generation=generation, log_reason="model_stop",
                                  reason="model_stop")
                else:
                    self._receipt(task.request_id, "stop_unconfirmed", log_generation=generation,
                                  log_reason=_cancel_log_reason(reply), reason=reply.get("reason", "model_stop"))
            return
        self._publish_path(task, stamp_ns, prediction.waypoints, prediction.waypoint_dt_s,
                           attempt_id=attempt_id, capture_stamp_ns=capture_stamp_ns)

    def _publish_path(self, task, stamp_ns, waypoints, waypoint_dt_s, *, attempt_id=None,
                      capture_stamp_ns=0, turn_angle_rad=0.0):
        with self._ready:
            if self._desired is not task or self._manual_blocked or self._closed:
                return
            if task.one_shot and not turn_angle_rad and not self._is_fresh_after_turn(capture_stamp_ns):
                self._require_new_frame(task)
                return
            self._sequence += 1
            trajectory = LightNavTrajectory(task.request_id, self._sequence, stamp_ns,
                                            waypoints, waypoint_dt_s, task.archive_context, attempt_id,
                                            capture_stamp_ns, turn_angle_rad, task.one_shot)
            previous = self._submitted
            self._submitted = trajectory
            if self._tracking is None or self._tracking.request_id != task.request_id:
                self._receipt(task.request_id, "submitted", sequence=self._sequence)
            else:
                self._log_state(task.request_id, "submitted", generation=trajectory.sequence)
        try:
            self._publish(trajectory)
        except Exception as error:
            with self._ready:
                self._prediction_error = str(error)
                if self._submitted is trajectory:
                    self._submitted = previous
                    if self._tracking is None or self._tracking.request_id != task.request_id:
                        self._receipt(task.request_id, "publish_failed", log_generation=trajectory.sequence,
                                      log_reason="publish_failed", reason=str(error))
                        if task.one_shot:
                            self._desired = None
                        return
                self._log_state(task.request_id, "publish_failed", generation=trajectory.sequence,
                                reason="publish_failed")
