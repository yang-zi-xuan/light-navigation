"""Persistent native LightNav session and single-flight, latest-frame task scheduler."""
from __future__ import annotations

import base64
from collections import OrderedDict
from dataclasses import dataclass
import ipaddress
import json
import math
import os
import socket
import threading
import time
import uuid
from urllib.parse import urlsplit

from .decision_journal import safe_emit


HORIZON = 10
MAX_REQUEST_BYTES = 64 * 1024 * 1024
NAVIGATION_CAMERAS = {"phone": "pinhole", "insta360": "panorama"}


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Prediction:
    waypoints: tuple
    waypoint_dt_s: float
    stop: bool
    response_metadata: dict


class ModelReplyError(ValueError):
    """A single unsuccessful prediction with a synchronized, reusable connection."""


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class LightNavSession:
    """One WebSocket and one model episode, shared by the bridge and previews."""
    def __init__(self, url=None, timeout=8.0, *, connector=None, camera="pinhole"):
        self.camera = camera
        self.url = url or os.environ.get("LIGHTNAV_WS_URL", "ws://127.0.0.1:18050")
        self.timeout = timeout
        self.connector = connector
        self.connection = None
        self.horizon = None
        self.waypoint_dt_s = None

    def __enter__(self):
        endpoint = urlsplit(self.url)
        if (endpoint.scheme not in {"ws", "wss"} or not endpoint.hostname or endpoint.username is not None
                or endpoint.password is not None or endpoint.query or endpoint.fragment):
            raise ValueError("invalid LightNav WebSocket endpoint")
        sock = socket.create_connection((endpoint.hostname, endpoint.port or (443 if endpoint.scheme == "wss" else 80)),
                                        timeout=self.timeout)
        try:
            if endpoint.scheme == "ws" and not ipaddress.ip_address(sock.getpeername()[0]).is_loopback:
                raise ValueError("cleartext LightNav requires a loopback SSH relay")
            if self.connector is None:
                from websockets.sync.client import connect
            else:
                connect = self.connector
            self.connection = connect(self.url, sock=sock, open_timeout=self.timeout,
                                      close_timeout=1, compression=None, max_size=MAX_REQUEST_BYTES)
            login = self._exchange("login", {"clientId": "astra-navigation"})
            self.horizon = login.get("horizon")
            self.waypoint_dt_s = login.get("waypoint_dt_s")
            if (login.get("task") != "vlnce" or self.horizon != HORIZON or
                    not _finite(self.waypoint_dt_s) or self.waypoint_dt_s <= 0):
                raise ValueError("unsupported LightNav episode parameters")
            self._exchange("reset", {"camera": self.camera})
            return self
        except BaseException:
            try:
                self.close()
            finally:
                sock.close()
            raise

    def _exchange(self, action, data):
        self.connection.send(json.dumps({"action": action, "data": data}, ensure_ascii=False, separators=(",", ":")))
        raw = self.connection.recv(timeout=self.timeout)
        if not isinstance(raw, str):
            raise RuntimeError("LightNav returned a non-text reply")
        message = json.loads(raw)
        if not isinstance(message, dict) or message.get("action") != action or not isinstance(message.get("data"), dict):
            raise RuntimeError("invalid LightNav response envelope")
        response = message["data"]
        if type(response.get("rc")) is not int:
            raise RuntimeError("missing LightNav reply code")
        if response["rc"] != 0:
            if action == "next" and response.get("seq") == data.get("seq"):
                raise ModelReplyError("LightNav next returned rc={}".format(response["rc"]))
            raise RuntimeError("LightNav {} returned rc={}".format(action, response["rc"]))
        return response

    def predict(self, instruction, seq, jpeg):
        if len(jpeg) * 4 // 3 + 8192 > MAX_REQUEST_BYTES:
            raise ModelReplyError("LightNav image too large")
        response = self._exchange("next", {"seq": seq, "instruction": instruction,
                                           "image": base64.b64encode(jpeg).decode("ascii")})
        if type(response.get("seq")) is not int or response["seq"] != seq:
            raise RuntimeError("LightNav reply sequence mismatch")
        actions = response.get("actions")
        rows = actions.get("actions") if isinstance(actions, dict) else None
        dt = response.get("waypoint_dt_s")
        if (not isinstance(rows, list) or len(rows) != self.horizon or
                any(not isinstance(row, list) or len(row) != 3 or not all(_finite(v) for v in row) for row in rows)
                or not _finite(dt) or dt <= 0 or type(response.get("stop")) is not bool):
            raise ModelReplyError("invalid LightNav waypoint prediction")
        metadata = {key: response.get(key) for key in ("seq", "latency_ms", "pointing", "visible")}
        metadata["step"] = actions.get("step")
        return Prediction(tuple(Pose2D(*row) for row in rows), dt, response["stop"], metadata)

    def close(self):
        if self.connection is not None:
            try:
                self.connection.close()
            finally:
                self.connection = None

    def __exit__(self, *exc):
        self.close()


@dataclass(frozen=True)
class LightNavTrajectory:
    request_id: str
    sequence: int
    inference_sequence: int
    observation_capture_stamp_ns: int
    waypoints: tuple
    waypoint_dt_s: float
    task_started_at_ns: int = 0


@dataclass(frozen=True)
class _Task:
    request_id: str
    instruction: str
    camera_source: str
    context: dict


class LightNavNavigation:
    """Serialize ownership and publication, leaving network I/O outside the control lock."""
    def __init__(self, publish, cancel, *, session_factory=LightNavSession, round_sink=None, journal=None):
        self.publish = publish
        self.cancel = cancel
        self.session_factory = session_factory
        self.round_sink = round_sink
        self.journal = journal
        self.ready = threading.Condition()
        self.motion = threading.Lock()
        self.task = None
        self.frame = None
        self.curve = None
        self.last_status = {}
        self.receipts = OrderedDict()
        self.latest_prediction = {}
        self.unconfirmed_task = None
        self.generation = 0
        self.closed = False
        self.blocked = False
        self.camera_source = "phone"
        self.inference_phase = "idle"
        self.last_frame_ns = dict.fromkeys(NAVIGATION_CAMERAS, 0)
        self.odom_history_start_ns = None
        self.worker = threading.Thread(target=self._run, name="lightnav-inference", daemon=True)
        self.worker.start()

    def add_frame(self, source, stamp_ns, jpeg, capture_stamp_ns=None, frame_timing=None):
        if source not in NAVIGATION_CAMERAS or not isinstance(jpeg, bytes) or not jpeg.startswith(b"\xff\xd8"):
            return False
        if type(capture_stamp_ns) is not int or capture_stamp_ns <= 0:
            return False
        with self.ready:
            if self.closed or capture_stamp_ns <= self.last_frame_ns[source]:
                return False
            self.last_frame_ns[source] = capture_stamp_ns
            if self.task is None or source != self.task.camera_source:
                return False
            self.frame = (capture_stamp_ns, jpeg, frame_timing)
            self.ready.notify_all()
            return True

    def _record(self, task, state, **details):
        reply = {"ok": True, "request_id": task.request_id, "state": state, "camera_source": task.camera_source, **details}
        self.receipts[task.request_id] = reply
        self.receipts.move_to_end(task.request_id)
        if len(self.receipts) > 4096:
            self.receipts.popitem(last=False)
        safe_emit(self.journal, "lightnav.request.state", archive_model="lightnav",
                  **task.context, **{k: v for k, v in reply.items() if k != "ok"})
        return reply.copy()

    def navigate(self, instruction, *, camera_source="phone", **context):
        if not isinstance(instruction, str) or not 0 < len(instruction.strip()) <= 2000:
            return {"ok": False, "reason": "invalid_instruction"}
        if not isinstance(camera_source, str) or camera_source not in NAVIGATION_CAMERAS:
            return {"ok": False, "reason": "invalid_camera_source"}
        with self.motion, self.ready:
            if self.unconfirmed_task is not None:
                return {"ok": False, "reason": "stop_unconfirmed"}
            if self.closed or self.blocked:
                return {"ok": False, "reason": "session_closed" if self.closed else "manual_control_active"}
            if self.task is not None:
                self._record(self.task, "superseded")
            request_id = uuid.uuid4().hex
            context = dict(context)
            if "task_id" in context:
                context["source_task_id"] = context["task_id"]
            context.update(task_started_at_ns=time.time_ns(), task_id=request_id)
            self.camera_source = camera_source
            self.task = _Task(request_id, instruction.strip(), camera_source, context)
            self.inference_phase = "connecting"
            self.frame = None
            self.ready.notify_all()
            return self._record(self.task, "waiting_frame", accepted=True)

    def query(self, request_id):
        with self.ready:
            reply = self.receipts.get(request_id, {"ok": False, "error": "request_id_unknown"}).copy()
            if self.latest_prediction.get("request_id") == request_id:
                reply["prediction"] = self.latest_prediction.copy()
            return reply

    def status(self):
        with self.ready:
            return {"ok": True, "camera_source": self.camera_source, "execution_mode": "lidar_closed_loop",
                    "inference_phase": self.inference_phase if self.task else "idle",
                    "active_request_id": self.task.request_id if self.task else None,
                    "submitted_request_id": self.curve.request_id if self.curve else None,
                    "latest_capture_stamp_ns": self.last_frame_ns[self.camera_source],
                    "latest_prediction": self.latest_prediction.copy(), "tracker": self.last_status.copy()}

    def set_manual_blocked(self, blocked):
        with self.ready:
            self.blocked = bool(blocked)
            self.ready.notify_all()

    def update_odom_history(self, start_ns):
        if type(start_ns) is int and start_ns >= 0:
            with self.ready:
                self.odom_history_start_ns = start_ns
                self.ready.notify_all()

    def _stop(self, reason, expected=None, success_state="stopped"):
        # motion is held by the caller. Never wait for a ROS service under the condition lock.
        with self.ready:
            if expected is not None and self.task is not expected:
                return {"ok": False, "reason": "superseded"}
            task = self.task or self.unconfirmed_task
            self.task = self.frame = None
            self.ready.notify_all()
        try:
            reply = self.cancel()
            if not isinstance(reply, dict):
                raise RuntimeError("invalid tracker reply")
        except Exception:
            reply = {"stopped": False, "reason": "tracker_cancel_failed"}
        stopped = reply.get("stopped") is True
        with self.ready:
            if stopped:
                self.curve = None
            self.unconfirmed_task = None if stopped else task
            if task:
                self._record(task, success_state if stopped else "stop_unconfirmed",
                             reason=reason, cancel_reply=reply)
        return {"ok": stopped, "cancelled": stopped, **reply}

    def stop(self, reason):
        with self.motion:
            return self._stop(reason)

    def manual_takeover(self):
        return self.stop("manual_takeover")

    def update_tracker_status(self, status):
        with self.ready:
            self.last_status = dict(status)
            task = self.task
            reason = status.get("reason")
            if not task:
                return
            if reason in {"localization_lost", "localization_reset"}:
                # The tracker already zeroed and invalidated its path in this callback.
                self.task = self.curve = self.frame = None
                self._record(task, "execution_failed", reason=reason)
                self.ready.notify_all()
            elif (status.get("request_id") == task.request_id and self.curve is not None
                    and status.get("trajectory_sequence") == self.curve.sequence):
                if reason in {"trajectory_accepted", "trajectory_replaced", "trajectory_exhausted"}:
                    self._record(task, "waiting_trajectory" if reason == "trajectory_exhausted" else "tracking",
                                 reason=reason, sequence=self.curve.inference_sequence)
                elif reason in {"capture_pose_unavailable", "capture_outside_history"}:
                    self._record(task, "waiting_trajectory", reason=reason, sequence=self.curve.inference_sequence)

    def close(self):
        with self.motion:
            with self.ready:
                if self.closed:
                    return
                self.closed = True
                need_stop = self.task is not None or self.curve is not None
                self.ready.notify_all()
            if need_stop:
                self._stop("session_closed")
        if self.worker is not threading.current_thread():
            self.worker.join(timeout=0.5)

    def _next_frame(self, task, earliest):
        with self.ready:
            if self.task is task:
                self.inference_phase = "waiting_frame"
            while not self.closed and self.task is task:
                wait = earliest - time.monotonic()
                lower_bound = self.odom_history_start_ns
                if self.frame is not None and lower_bound and self.frame[0] < lower_bound:
                    self.frame = None
                eligible = self.frame is not None and lower_bound != 0
                if eligible and wait <= 0:
                    selected = self.frame
                    self.frame = None
                    self.inference_phase = "predicting"
                    return selected
                self.ready.wait(timeout=wait if eligible else None)
        return None

    def _commit(self, task, seq, capture, prediction):
        with self.motion:
            with self.ready:
                if self.task is not task or self.blocked or self.closed:
                    return "discarded"
                if not prediction.stop:
                    self.generation += 1
                    curve = LightNavTrajectory(task.request_id, self.generation, seq, capture,
                                               prediction.waypoints, prediction.waypoint_dt_s,
                                               task.context["task_started_at_ns"])
                    self.publish(curve)
                    self.curve = curve
                    self._record(task, "submitted", sequence=seq, generation=self.generation)
                    return "published"
            self._stop("model_stop", expected=task, success_state="completed")
            return "model_stop"

    def _episode(self, task):
        camera_model = NAVIGATION_CAMERAS[task.camera_source]
        with self.session_factory(camera=camera_model) as session:
            seq = 0
            next_tick = 0.0
            while True:
                frame = self._next_frame(task, next_tick)
                if frame is None:
                    return
                capture, jpeg, frame_timing = frame
                seq += 1
                sent_ns = time.time_ns()
                next_tick = time.monotonic() + session.waypoint_dt_s
                record = dict(task.context, request_id=task.request_id, seq=seq, inference_sequence=seq,
                              camera_source=task.camera_source, camera_model=camera_model,
                              instruction=task.instruction, capture_stamp_ns=capture, sent_ns=sent_ns,
                              pointing=None, visible=None, stop=None, waypoints=[], frame_timing=frame_timing)
                try:
                    prediction = session.predict(task.instruction, seq, jpeg)
                    record.update(prediction.response_metadata, received_ns=time.time_ns(), stop=prediction.stop,
                                  waypoint_dt_s=prediction.waypoint_dt_s,
                                  waypoints=[[p.x, p.y, p.yaw] for p in prediction.waypoints])
                    record["outcome"] = self._commit(task, seq, capture, prediction)
                    with self.ready:
                        if record["outcome"] != "discarded":
                            self.latest_prediction = {k: record[k] for k in ("request_id", "seq", "stop", "camera_source",
                                                      "capture_stamp_ns", "waypoint_dt_s", "waypoints")}
                except ModelReplyError as exc:
                    record.update(outcome="prediction_failed", error=str(exc))
                    with self.ready:
                        if self.task is task:
                            self._record(task, "waiting_trajectory", sequence=seq, reason=str(exc))
                except Exception as exc:
                    record.update(outcome="episode_interrupted", error=type(exc).__name__)
                    raise
                finally:
                    record.setdefault("received_ns", time.time_ns())
                    if self.round_sink is not None:
                        try:
                            self.round_sink(record, jpeg)
                        except Exception as exc:
                            safe_emit(self.journal, "lightnav.round.archive_failed", request_id=task.request_id,
                                      seq=seq, error_type=type(exc).__name__)
                if record["outcome"] == "model_stop":
                    return

    def _run(self):
        while True:
            with self.ready:
                self.ready.wait_for(lambda: self.closed or self.task is not None)
                if self.closed:
                    return
                task = self.task
            try:
                self._episode(task)
            except Exception as exc:
                with self.motion:
                    self._stop("episode_interrupted:" + type(exc).__name__, expected=task,
                               success_state="interrupted")
