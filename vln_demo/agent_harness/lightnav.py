"""LightNav HTTPS client and the frame-to-trajectory handoff."""

from __future__ import annotations

import base64
from collections import OrderedDict, deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import ssl
import threading
from typing import Callable, Optional
from urllib.error import HTTPError, URLError
from urllib.request import HTTPRedirectHandler, HTTPSHandler, ProxyHandler, Request, build_opener
import uuid


HORIZON = 10
FRAME_GAP_NS = 250_000_000
MAX_REQUEST_BYTES = 64 * 1024 * 1024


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


def _angle(yaw):
    return math.atan2(math.sin(yaw), math.cos(yaw))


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
            "model": "lightnav-0.5",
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
    frame_id: str
    origin: Pose2D
    waypoints: tuple[Pose2D, ...]
    waypoint_dt_s: float


@dataclass(frozen=True)
class _Frame:
    stamp_ns: int
    jpeg: bytes


@dataclass(frozen=True)
class _Odom:
    stamp_ns: int
    frame_id: str
    pose: Pose2D


@dataclass(frozen=True)
class _Task:
    request_id: str
    instruction: str
    first_window: tuple[_Frame, ...]


class LightNavNavigation:
    """Run one inference at a time and serialize changes sent to the tracker."""

    def __init__(
        self, *, publish: Callable[[LightNavTrajectory], None],
        cancel_tracker: Callable[[], dict], predict: Optional[Callable] = None, window_size: int = 8,
    ):
        if not 2 <= window_size <= 64:
            raise ValueError("window_size must be between 2 and 64")
        self._window_size = window_size
        self._frames = deque(maxlen=64)
        self._odom = deque(maxlen=4096)
        self._observations = OrderedDict()
        self._receipts = OrderedDict()
        self._publish = publish
        self._cancel_tracker = cancel_tracker
        self._predict = predict or LightNavClient().predict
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

    def add_frame(self, stamp_ns, jpeg):
        if not jpeg or stamp_ns <= 0:
            return
        with self._ready:
            if self._frames:
                delta = stamp_ns - self._frames[-1].stamp_ns
                if delta <= 0:
                    return
                if delta > FRAME_GAP_NS:
                    self._frames.clear()
            self._frames.append(_Frame(stamp_ns, bytes(jpeg)))
            self._ready.notify()

    def add_odometry(self, stamp_ns, x, y, yaw, frame_id="map"):
        if stamp_ns <= 0 or not frame_id or not all(_number(value) for value in (x, y, yaw)):
            return
        with self._ready:
            if self._odom and frame_id != self._odom[-1].frame_id:
                self._odom.clear()
                self._observations.clear()
            if self._odom and stamp_ns <= self._odom[-1].stamp_ns:
                return
            self._odom.append(_Odom(stamp_ns, frame_id, Pose2D(x, y, yaw)))
            self._ready.notify()

    def _find_pose(self, stamp_ns):
        after = None
        for sample in reversed(self._odom):
            if sample.stamp_ns == stamp_ns:
                return sample
            if sample.stamp_ns < stamp_ns:
                if after is None:
                    return None
                t = (stamp_ns - sample.stamp_ns) / (after.stamp_ns - sample.stamp_ns)
                start, end = sample.pose, after.pose
                return _Odom(stamp_ns, sample.frame_id, Pose2D(
                    start.x + (end.x - start.x) * t,
                    start.y + (end.y - start.y) * t,
                    _angle(start.yaw + _angle(end.yaw - start.yaw) * t),
                ))
            after = sample
        return None

    @staticmethod
    def _pose_info(odom):
        if odom is None:
            return {"available": False}
        return {
            "available": True, "pose_stamp_ns": odom.stamp_ns, "frame_id": odom.frame_id,
            "x": odom.pose.x, "y": odom.pose.y, "yaw": odom.pose.yaw,
            "yaw_deg": math.degrees(odom.pose.yaw),
        }

    def pose_at(self, stamp_ns):
        with self._ready:
            return self._pose_info(self._find_pose(stamp_ns))

    def bind_observation(self, token, stamp_ns):
        with self._ready:
            window = tuple(frame for frame in self._frames if frame.stamp_ns <= stamp_ns)[-self._window_size:]
            if len(window) != self._window_size or window[-1].stamp_ns != stamp_ns:
                return False
            self._observations[token] = window
            self._observations.move_to_end(token)
            if len(self._observations) > 32:
                self._observations.popitem(last=False)
            return True

    def navigate(self, instruction, observation_token):
        instruction = instruction.strip()
        if not instruction:
            return {"ok": False, "reason": "empty_instruction"}
        with self._motion, self._ready:
            if self._closed:
                return {"ok": False, "reason": "closed"}
            window = self._observations.get(observation_token)
            if window is None:
                return {"ok": False, "reason": "continuous_camera_observation_unavailable"}
            if self._desired and (self._tracking is None or self._desired.request_id != self._tracking.request_id):
                self._receipt(self._desired.request_id, "superseded")
            task = _Task(uuid.uuid4().hex, instruction, window)
            self._desired = task
            self._last_sent_ns = None
            self._prediction_error = None
            receipt = self._receipt(task.request_id, "pending")
            self._ready.notify()
            return receipt

    def _receipt(self, request_id, state, **extra):
        receipt = {"ok": True, "request_id": request_id, "state": state, **extra}
        self._receipts[request_id] = receipt
        self._receipts.move_to_end(request_id)
        if len(self._receipts) > 128:
            self._receipts.popitem(last=False)
        return dict(receipt)

    def query(self, request_id):
        with self._ready:
            if request_id not in self._receipts:
                return {"ok": False, "request_id": request_id, "reason": "unknown_request"}
            return dict(self._receipts[request_id])

    def status(self):
        with self._ready:
            return {
                "ok": True, "model": "lightnav-0.5", "state": "closed" if self._closed else "ready",
                "camera_frames": len(self._frames), "camera_window_size": self._window_size,
                "odometry": self._pose_info(self._odom[-1] if self._odom else None),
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
                affected = {item.request_id for item in canceled if item is not None}
                for request_id in affected:
                    self._receipt(request_id, "stopped" if stopped else "stop_unconfirmed",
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
        reached = status.get("reason") in {"goal_reached", "reached"}
        with self._ready:
            receipt = self._receipts.get(request_id, {})
            if receipt.get("state") in {"stopped", "stop_unconfirmed"}:
                return
            candidate, tracking = self._submitted, self._tracking
            if candidate and (request_id, sequence) == (candidate.request_id, candidate.sequence):
                if not status.get("has_path") and not reached:
                    return
                if tracking and tracking.request_id != candidate.request_id:
                    self._receipt(tracking.request_id, "superseded")
                self._tracking = tracking = candidate
                self._submitted = None
                self._receipt(candidate.request_id, "tracking", sequence=candidate.sequence)
            if reached and tracking and (request_id, sequence) == (tracking.request_id, tracking.sequence):
                self._receipt(tracking.request_id, "reached", sequence=tracking.sequence)

    def _pending(self):
        task = self._desired
        if task is None:
            return None
        window = task.first_window if self._last_sent_ns is None else tuple(self._frames)[-self._window_size:]
        if len(window) != self._window_size:
            return None
        stamp = window[-1].stamp_ns
        if self._last_sent_ns is not None and stamp <= self._last_sent_ns:
            return None
        odom = self._find_pose(stamp)
        if odom is None:
            return None
        return task, window, odom

    def _worker(self):
        while True:
            with self._ready:
                self._ready.wait_for(lambda: self._closed or self._pending() is not None)
                if self._closed:
                    return
                task, window, odom = self._pending()
                self._last_sent_ns = window[-1].stamp_ns
                self._inflight = task.request_id
                if all(item is None or item.request_id != task.request_id
                       for item in (self._tracking, self._submitted)):
                    self._receipt(task.request_id, "predicting")
            error = None
            try:
                prediction = self._predict(task.instruction, tuple(frame.jpeg for frame in window))
            except Exception as failure:
                prediction = None
                error = str(failure)
            with self._motion:
                with self._ready:
                    self._inflight = None
                    if self._closed or self._desired != task:
                        continue
                    self._prediction_error = error
                    self._model_state = "error" if error is not None else "responding"
                if prediction is None:
                    with self._ready:
                        if all(item is None or item.request_id != task.request_id
                               for item in (self._tracking, self._submitted)):
                            self._receipt(task.request_id, "prediction_failed", reason=error)
                    continue
                self._commit(task, odom, prediction)

    def _commit(self, task, odom, prediction):
        if prediction.stop:
            reply = self._cancel()
            with self._ready:
                self._desired = None
                self._submitted = None
                if reply.get("stopped", False):
                    if self._tracking and self._tracking.request_id != task.request_id:
                        self._receipt(self._tracking.request_id, "superseded")
                    self._tracking = None
                    self._receipt(task.request_id, "stopped", reason="model_stop")
                else:
                    self._receipt(task.request_id, "stop_unconfirmed", reason=reply.get("reason", "model_stop"))
            return
        pose = odom.pose
        cos_yaw, sin_yaw = math.cos(pose.yaw), math.sin(pose.yaw)
        points = tuple(
            Pose2D(pose.x + point.x * cos_yaw - point.y * sin_yaw,
                   pose.y + point.x * sin_yaw + point.y * cos_yaw, _angle(pose.yaw + point.yaw))
            for point in prediction.waypoints
        )
        self._sequence += 1
        trajectory = LightNavTrajectory(task.request_id, self._sequence, odom.stamp_ns, odom.frame_id,
                                        pose, points, prediction.waypoint_dt_s)
        with self._ready:
            previous = self._submitted
            self._submitted = trajectory
            if self._tracking is None or self._tracking.request_id != task.request_id:
                self._receipt(task.request_id, "submitted", sequence=self._sequence)
        try:
            self._publish(trajectory)
        except Exception as error:
            with self._ready:
                self._prediction_error = str(error)
                if self._submitted is trajectory:
                    self._submitted = previous
                    if self._tracking is None or self._tracking.request_id != task.request_id:
                        self._receipt(task.request_id, "publish_failed", reason=str(error))
