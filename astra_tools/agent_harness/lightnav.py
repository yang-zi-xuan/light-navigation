"""LightNav HTTPS client and the frame-to-trajectory handoff."""

from __future__ import annotations

import base64
from collections import OrderedDict
from collections.abc import Sequence
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import ssl
import threading
import time
from typing import Callable, Optional
from urllib.error import HTTPError, URLError
from urllib.request import HTTPRedirectHandler, HTTPSHandler, ProxyHandler, Request, build_opener
import uuid

from .decision_journal import safe_emit


HORIZON = 10
MAX_REQUEST_BYTES = 64 * 1024 * 1024
MODEL_NAME = "lightnav-0.5"
_CANCEL_REASONS = {
    "different_session_active", "invalid_session", "invalid_tracker_cancel_reply",
    "lightnav_tracker_cancel_unavailable", "lightnav_tracker_cancel_timeout",
    "lightnav_tracker_cancel_failed", "tracker_unavailable", "stop_unconfirmed",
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

    @classmethod
    def from_response(cls, value):
        content = value["choices"][0]["message"]["content"]
        data = json.loads(content)
        points = data["waypoints"]
        dt = data["waypoint_dt_s"]
        stop = data["stop"]
        if not _number(dt) or dt <= 0 or type(stop) is not bool:
            raise ValueError("invalid LightNav timing or stop field")
        if not isinstance(points, list) or len(points) != HORIZON:
            raise ValueError("LightNav must return ten waypoints")
        for point in points:
            if not isinstance(point, list) or len(point) != 3 or not all(_number(item) for item in point):
                raise ValueError("invalid LightNav waypoint")
        return cls(tuple(Pose2D(*point) for point in points), float(dt), stop)


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _cancel_log_reason(reply):
    reason = reply.get("reason")
    return reason if isinstance(reason, str) and reason in _CANCEL_REASONS else "stop_unconfirmed"


def _failure_log_details(failure):
    cause = failure.__cause__ or failure
    details = {"error_type": type(cause).__name__}
    if isinstance(cause, HTTPError) and type(cause.code) is int and 100 <= cause.code <= 599:
        details["http_status"] = cause.code
    return details


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        return None


class LightNavClient:
    def __init__(self, *, url=None, api_key_file=None, ca_file=None, timeout=6.0):
        self.url = (url or os.getenv("LIGHTNAV_BASE_URL", "https://lightnav-renlab.local:8051/v1")).rstrip("/")
        self.api_key_file = Path(api_key_file or os.getenv(
            "LIGHTNAV_API_KEY_FILE", "/lightnav-assets/runtime/lan/api-key"))
        self.ca_file = Path(ca_file or os.getenv(
            "LIGHTNAV_CA_FILE", "/lightnav-assets/runtime/lan-ca.pem"))
        self.timeout = timeout
        self._opener = None

    def predict(self, instruction, frames):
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
        if not self.url.startswith("https://"):
            raise ValueError("LightNav URL must use HTTPS")
        key = self.api_key_file.read_text(encoding="utf-8").strip()
        if not key:
            raise ValueError("LightNav API key is empty")
        if self._opener is None:
            context = ssl.create_default_context(cafile=str(self.ca_file))
            self._opener = build_opener(ProxyHandler({}), HTTPSHandler(context=context), _NoRedirect())
        request = Request(self.url + "/chat/completions", body, {
            "Authorization": "Bearer " + key,
            "Content-Type": "application/json",
        })
        try:
            with self._opener.open(request, timeout=self.timeout) as response:
                return Prediction.from_response(json.load(response))
        except HTTPError as error:
            raise RuntimeError(f"LightNav HTTP {error.code}") from error
        except (URLError, TimeoutError) as error:
            raise RuntimeError(f"LightNav connection failed: {error}") from error


@dataclass(frozen=True)
class LightNavTrajectory:
    request_id: str
    sequence: int
    stamp_ns: int
    waypoints: tuple[Pose2D, ...]
    waypoint_dt_s: float


@dataclass(frozen=True)
class _Frame:
    source: str
    stamp_ns: int
    jpeg: bytes

    @classmethod
    def from_image(cls, source, stamp_ns, jpeg):
        if (not isinstance(source, str) or not source or type(stamp_ns) is not int or stamp_ns <= 0
                or not isinstance(jpeg, (bytes, bytearray, memoryview)) or not jpeg):
            return None
        return cls(source, stamp_ns, bytes(jpeg))


@dataclass(frozen=True)
class _Task:
    request_id: str
    instruction: str
    first_frame: _Frame


class LightNavNavigation:
    """Run one inference at a time and serialize changes sent to the tracker."""

    def __init__(
        self, *, publish: Callable[[LightNavTrajectory], None],
        cancel_tracker: Callable[[], dict], predict: Optional[Callable] = None, journal=None,
    ):
        self._latest_frames = {}
        self._observations = OrderedDict()
        self._receipts = OrderedDict()
        self._publish = publish
        self._cancel_tracker = cancel_tracker
        self._predict = predict or LightNavClient().predict
        self._journal = journal
        self._ready = threading.Condition()
        self._motion = threading.Lock()
        self._desired = None
        self._tracking = None
        self._submitted = None
        self._last_sent_ns = None
        self._inflight = None
        self._prediction_error = None
        self._model_state = "untested"
        self._sequence = 0
        self._closed = False
        self._thread = threading.Thread(target=self._worker, name="lightnav-inference", daemon=True)
        self._thread.start()

    def _update_latest_frame(self, frame):
        previous = self._latest_frames.get(frame.source)
        if previous is not None and frame.stamp_ns <= previous.stamp_ns:
            return
        self._latest_frames[frame.source] = frame
        if self._desired is not None and self._desired.first_frame.source == frame.source:
            self._ready.notify()

    def add_frame(self, source, stamp_ns, jpeg):
        frame = _Frame.from_image(source, stamp_ns, jpeg)
        if frame is None:
            return
        with self._ready:
            self._update_latest_frame(frame)

    def bind_observation(self, token, source, stamp_ns, jpeg):
        frame = _Frame.from_image(source, stamp_ns, jpeg)
        if frame is None:
            return False
        with self._ready:
            self._update_latest_frame(frame)
            self._observations[token] = frame
            self._observations.move_to_end(token)
            if len(self._observations) > 32:
                self._observations.popitem(last=False)
            return True

    def active_source(self):
        with self._ready:
            return self._desired.first_frame.source if self._desired else None

    def navigate(self, instruction, observation_tokens):
        instruction = instruction.strip()
        if not instruction:
            return {"ok": False, "reason": "empty_instruction"}
        if not isinstance(observation_tokens, Sequence) or isinstance(observation_tokens, (str, bytes, bytearray)):
            return {"ok": False, "reason": "invalid_observation_tokens"}
        tokens = tuple(observation_tokens)
        if not tokens or any(not isinstance(token, str) or not token for token in tokens):
            return {"ok": False, "reason": "invalid_observation_tokens"}
        with self._motion, self._ready:
            if self._closed:
                return {"ok": False, "reason": "closed"}
            frames = tuple(self._observations.get(token) for token in tokens)
            if any(frame is None for frame in frames):
                return {"ok": False, "reason": "camera_observation_unavailable"}
            if len({frame.source for frame in frames}) != len(frames):
                return {"ok": False, "reason": "duplicate_camera_source"}
            if len(frames) > 1:
                return {"ok": False, "reason": "multiview_backend_unavailable"}
            frame, = frames
            if self._desired and (self._tracking is None or self._desired.request_id != self._tracking.request_id):
                self._receipt(self._desired.request_id, "superseded", log_reason="request_replaced",
                              log_generation=self._request_generation(self._desired.request_id))
            task = _Task(uuid.uuid4().hex, instruction, frame)
            self._desired = task
            self._last_sent_ns = None
            self._prediction_error = None
            receipt = self._receipt(task.request_id, "pending")
            self._ready.notify()
            return receipt

    def _log_state(self, request_id, state, *, generation=None, reason=None):
        safe_emit(self._journal, "lightnav.request.state", request_id=request_id, state=state,
                  generation=generation, reason=reason)

    def _receipt(self, request_id, state, *, log_generation=None, log_reason=None, **extra):
        receipt = {"ok": True, "request_id": request_id, "state": state, **extra}
        self._receipts[request_id] = receipt
        self._receipts.move_to_end(request_id)
        if len(self._receipts) > 128:
            self._receipts.popitem(last=False)
        self._log_state(request_id, state, generation=extra.get("sequence", log_generation), reason=log_reason)
        return dict(receipt)

    def query(self, request_id):
        with self._ready:
            if request_id not in self._receipts:
                return {"ok": False, "request_id": request_id, "reason": "unknown_request"}
            return dict(self._receipts[request_id])

    def status(self):
        with self._ready:
            return {
                "ok": True, "model": MODEL_NAME, "state": "closed" if self._closed else "ready",
                "camera_frames": int(bool(self._latest_frames)), "camera_window_size": 1,
                "camera_source": self._desired.first_frame.source if self._desired else None,
                "execution_mode": "open_loop",
                "active_request_id": self._desired.request_id if self._desired else None,
                "tracking_request_id": self._tracking.request_id if self._tracking else None,
                "submitted_request_id": self._submitted.request_id if self._submitted else None,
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

    def stop(self, reason):
        with self._motion:
            with self._ready:
                canceled = (self._desired, self._tracking, self._submitted)
                self._desired = None
                self._submitted = None
                self._ready.notify()
            reply = self._cancel()
            with self._ready:
                stopped = reply.get("stopped", False)
                affected = {item.request_id: None for item in canceled if item is not None}
                for trajectory in canceled[1:]:
                    if trajectory is not None:
                        affected[trajectory.request_id] = trajectory.sequence
                stop_reason = "session_closed" if reason == "session_closed" else "operator_stop"
                for request_id, generation in affected.items():
                    self._receipt(request_id, "stopped" if stopped else "stop_unconfirmed",
                                  log_generation=generation,
                                  log_reason=stop_reason if stopped else _cancel_log_reason(reply),
                                  reason=reason if stopped else reply.get("reason", "stop_unconfirmed"))
                if stopped:
                    self._tracking = None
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
        elapsed = status.get("reason") == "trajectory_elapsed"
        with self._ready:
            receipt = self._receipts.get(request_id, {})
            if receipt.get("state") in {"stopped", "stop_unconfirmed"}:
                return
            candidate, tracking = self._submitted, self._tracking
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
            if elapsed and tracking and (request_id, sequence) == (tracking.request_id, tracking.sequence):
                self._tracking = None
                self._receipt(tracking.request_id, "completed", sequence=tracking.sequence,
                              log_reason="trajectory_elapsed", reason="trajectory_elapsed")

    def _pending(self):
        task = self._desired
        if task is None:
            return None
        if self._last_sent_ns is None:
            return task, task.first_frame
        frame = self._latest_frames[task.first_frame.source]
        if frame.stamp_ns <= self._last_sent_ns:
            return None
        return task, frame

    def _worker(self):
        while True:
            with self._ready:
                self._ready.wait_for(lambda: self._closed or self._pending() is not None)
                if self._closed:
                    return
                task, frame = self._pending()
                self._last_sent_ns = frame.stamp_ns
                self._inflight = task.request_id
                if all(item is None or item.request_id != task.request_id
                       for item in (self._tracking, self._submitted)):
                    self._receipt(task.request_id, "predicting")
            attempt = None
            if self._journal is not None:
                attempt = {
                    "request_id": task.request_id, "attempt_id": uuid.uuid4().hex, "model": MODEL_NAME,
                    "camera_source": frame.source, "frame_count": 1, "frame_stamps_ns": [frame.stamp_ns],
                }
                safe_emit(self._journal, "lightnav.inference.started", **attempt)
            started_ns = time.monotonic_ns() if attempt is not None else None
            error = None
            failure_details = None
            try:
                prediction = self._predict(task.instruction, (frame.jpeg,))
            except Exception as failure:
                prediction = None
                error = str(failure)
                if attempt is not None:
                    failure_details = _failure_log_details(failure)
            elapsed_ms = None if started_ns is None else (time.monotonic_ns() - started_ns) / 1_000_000
            with self._motion:
                with self._ready:
                    self._inflight = None
                    outdated = self._closed or self._desired != task
                    if not outdated:
                        self._prediction_error = error
                        self._model_state = "error" if error is not None else "responding"
                if attempt is not None:
                    self._log_prediction(attempt, prediction, failure_details, elapsed_ms, outdated)
                if outdated:
                    continue
                if prediction is None:
                    with self._ready:
                        generation = self._request_generation(task.request_id)
                        if generation is None:
                            self._receipt(task.request_id, "prediction_failed", log_reason="prediction_failed",
                                          reason=error)
                        else:
                            self._log_state(task.request_id, "prediction_failed", generation=generation,
                                            reason="prediction_failed")
                    continue
                self._commit(task, frame.stamp_ns, prediction)

    def _log_prediction(self, attempt, prediction, failure_details, elapsed_ms, outdated):
        result = failure_details or {}
        if isinstance(prediction, Prediction):
            result.update(waypoints=[[point.x, point.y, point.yaw] for point in prediction.waypoints],
                          waypoint_dt_s=prediction.waypoint_dt_s, stop=prediction.stop)
        safe_emit(self._journal, "lightnav.inference.finished", **attempt, **result,
                  elapsed_ms=elapsed_ms, outcome="error" if prediction is None else "success", outdated=outdated)

    def _request_generation(self, request_id):
        for trajectory in (self._submitted, self._tracking):
            if trajectory is not None and trajectory.request_id == request_id:
                return trajectory.sequence
        return None

    def _commit(self, task, stamp_ns, prediction):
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
                    self._receipt(task.request_id, "stopped", log_generation=generation, log_reason="model_stop",
                                  reason="model_stop")
                else:
                    self._receipt(task.request_id, "stop_unconfirmed", log_generation=generation,
                                  log_reason=_cancel_log_reason(reply), reason=reply.get("reason", "model_stop"))
            return
        self._sequence += 1
        trajectory = LightNavTrajectory(task.request_id, self._sequence, stamp_ns,
                                        prediction.waypoints, prediction.waypoint_dt_s)
        with self._ready:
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
                        return
                self._log_state(task.request_id, "publish_failed", generation=trajectory.sequence,
                                reason="publish_failed")
