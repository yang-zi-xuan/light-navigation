"""Persistent native LightNav session and single-flight, latest-frame task scheduler."""
from __future__ import annotations

import base64
from collections import OrderedDict, deque
from contextlib import ExitStack
from dataclasses import dataclass
import errno
import ipaddress
import json
import math
import os
from pathlib import Path
import socket
import ssl
import threading
import time
import uuid
from urllib.parse import urlsplit

from . import amap_switch
from .decision_journal import safe_emit
from .navigation_notices import notice_condition
from .phone_navigation import instruction_with_amap


HORIZON = 10
MAX_REQUEST_BYTES = 64 * 1024 * 1024
TRACKER_HEARTBEAT_S = 0.1
NOTICE_HISTORY_LIMIT = 32
NAVIGATION_CAMERAS = {"phone": "pinhole", "insta360": "panorama"}
ODOMETRY_SOURCES = ("lidar", "body")


def configured_odometry_source(source=None):
    if source is None:
        source = os.environ.get("ASTRA_ODOMETRY_SOURCE", "lidar")
    if source not in ODOMETRY_SOURCES:
        raise ValueError("invalid odometry source: %s" % source)
    return source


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


def _retry_reason(exc):
    if isinstance(exc, (TimeoutError, socket.timeout)):
        return "inference_timeout"
    if isinstance(exc, (ConnectionError, EOFError)) or (
            isinstance(exc, OSError) and exc.errno in (errno.ENETDOWN, errno.ENETUNREACH, errno.EHOSTUNREACH)):
        return "inference_disconnected"
    if type(exc).__module__.startswith("websockets."):
        from websockets.exceptions import ConnectionClosed, InvalidMessage
        if isinstance(exc, ConnectionClosed):
            # A missing close frame can follow loss of the hotspot. Protocol
            # rejections from either side must still end the failed episode.
            close = exc.rcvd or exc.sent
            if close is None or close.code in (1000, 1001, 1006, 1011, 1012, 1013):
                return "inference_disconnected"
        if isinstance(exc, InvalidMessage) and isinstance(exc.__cause__, (EOFError, ConnectionError)):
            return "inference_disconnected"
    return None


def _finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class LightNavSession:
    """One WebSocket and one model episode, shared by the bridge and previews."""
    def __init__(self, url=None, timeout=8.0, *, connector=None, camera="pinhole"):
        self.camera = camera
        self.configured_url = os.environ.get("LIGHTNAV_WS_URL", "ws://127.0.0.1:18050")
        self.url = url or self.configured_url
        self.timeout = timeout
        self.connector = connector
        self.connection = None
        self._socket = None
        self.interrupted = threading.Event()
        self.horizon = None
        self.waypoint_dt_s = None
        self.binary_images = False

    def _tls_options(self):
        # Only use the site's credentials for the exact WSS URL they accompany.
        if self.url != self.configured_url or urlsplit(self.url).scheme != "wss":
            return {}
        options = {}
        ca_file = os.environ.get("LIGHTNAV_WS_CA_FILE")
        if ca_file:
            context = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
            context.load_verify_locations(cafile=str(Path(os.path.expandvars(os.path.expanduser(ca_file)))))
            # OpenSSL 1.1.1 supports trusting this private endpoint certificate
            # directly; Python 3.8 doesn't expose a name for the flag yet.
            context.verify_flags |= getattr(ssl, "VERIFY_X509_PARTIAL_CHAIN", 0x80000)
            options["ssl_context"] = context
        token_file = os.environ.get("LIGHTNAV_WS_TOKEN_FILE")
        if token_file:
            path = Path(os.path.expandvars(os.path.expanduser(token_file)))
            token = path.read_text(encoding="ascii").strip()
            if not token or any(ord(char) < 33 or ord(char) > 126 for char in token):
                raise ValueError("invalid LightNav WebSocket token file")
            options["additional_headers"] = {"Authorization": "Bearer " + token}
        return options

    def __enter__(self):
        if self.interrupted.is_set():
            raise InterruptedError("LightNav episode invalidated")
        endpoint = urlsplit(self.url)
        if (endpoint.scheme not in {"ws", "wss"} or not endpoint.hostname or endpoint.username is not None
                or endpoint.password is not None or endpoint.query or endpoint.fragment):
            raise ValueError("invalid LightNav WebSocket endpoint")
        sock = socket.create_connection((endpoint.hostname, endpoint.port or (443 if endpoint.scheme == "wss" else 80)),
                                        timeout=self.timeout)
        try:
            # SSL takes ownership of the original fd during the handshake.
            # Keep a handle to the same TCP connection for immediate cancellation.
            self._socket = sock.dup() if endpoint.scheme == "wss" else sock
            if self.interrupted.is_set():
                raise InterruptedError("LightNav episode invalidated")
            if endpoint.scheme == "ws" and not ipaddress.ip_address(sock.getpeername()[0]).is_loopback:
                raise ValueError("cleartext LightNav requires a loopback SSH relay")
            if self.connector is None:
                from websockets.sync.client import connect
            else:
                connect = self.connector
            # create_connection's TCP deadline must not become the background
            # WebSocket reader's lifetime when the camera or route is idle.
            sock.settimeout(None)
            self.connection = connect(self.url, sock=sock, open_timeout=self.timeout,
                                      close_timeout=1, compression=None, max_size=MAX_REQUEST_BYTES,
                                      **self._tls_options())
            # The server processes messages in order. Both setup requests can
            # travel together while their acknowledgments are checked separately.
            self._send("login", {"clientId": "astra-navigation"})
            self._send("reset", {"camera": self.camera})
            login = self._receive("login")
            self.binary_images = login.get("image_transport") == "binary_jpeg_v1"
            self.horizon = login.get("horizon")
            self.waypoint_dt_s = login.get("waypoint_dt_s")
            if (login.get("task") != "vlnce" or self.horizon != HORIZON or
                    not _finite(self.waypoint_dt_s) or self.waypoint_dt_s <= 0):
                raise ValueError("unsupported LightNav episode parameters")
            self._receive("reset")
            return self
        except BaseException:
            try:
                self.close()
            finally:
                sock.close()
            raise

    def _send(self, action, data, jpeg=None):
        if self.interrupted.is_set():
            raise InterruptedError("LightNav episode invalidated")
        if jpeg is not None:
            if self.binary_images:
                header = json.dumps({"action": action, "data": data}, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
                size = 4 + len(header) + len(jpeg)
                if size > MAX_REQUEST_BYTES:
                    raise ModelReplyError("LightNav image too large")
                self.connection.send(len(header).to_bytes(4, "big") + header + jpeg)
                return size
            if len(jpeg) * 4 // 3 + 8192 > MAX_REQUEST_BYTES:
                raise ModelReplyError("LightNav image too large")
            data = {**data, "image": base64.b64encode(jpeg).decode("ascii")}
        message = json.dumps({"action": action, "data": data}, ensure_ascii=False, separators=(",", ":"))
        payload = message.encode("utf-8")
        if len(payload) > MAX_REQUEST_BYTES:
            raise ModelReplyError("LightNav message too large")
        self.connection.send(message)
        return len(payload)

    def _receive(self, action, seq=None):
        raw = self.connection.recv(timeout=self.timeout)
        if self.interrupted.is_set():
            raise InterruptedError("LightNav episode invalidated")
        if not isinstance(raw, str):
            raise RuntimeError("LightNav returned a non-text reply")
        message = json.loads(raw)
        if not isinstance(message, dict) or message.get("action") != action or not isinstance(message.get("data"), dict):
            raise RuntimeError("invalid LightNav response envelope")
        response = message["data"]
        if type(response.get("rc")) is not int:
            raise RuntimeError("missing LightNav reply code")
        if response["rc"] != 0:
            if action == "next" and response.get("seq") == seq:
                raise ModelReplyError("LightNav next returned rc={}".format(response["rc"]))
            raise RuntimeError("LightNav {} returned rc={}".format(action, response["rc"]))
        return response

    def predict(self, instruction, seq, jpeg):
        start = time.monotonic()
        request_size = self._send("next", {"seq": seq, "instruction": instruction}, jpeg)
        sent = time.monotonic()
        response = self._receive("next", seq)
        received = time.monotonic()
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
        metadata.update(step=actions.get("step"), image_transport="binary_jpeg_v1" if self.binary_images else "base64_json",
                        jpeg_bytes=len(jpeg), request_bytes=request_size)
        metadata.update(client_send_ms=round((sent - start) * 1000, 3),
                        client_reply_wait_ms=round((received - sent) * 1000, 3))
        timings = response.get("timings_ms")
        if isinstance(timings, dict):
            for key in ("queue_wait_ms", "llm_ms", "vit_ms"):
                if _finite(timings.get(key)) and timings[key] >= 0:
                    metadata["server_" + key] = timings[key]
        return Prediction(tuple(Pose2D(*row) for row in rows), dt, response["stop"], metadata)

    def close(self):
        try:
            if self.connection is not None:
                self.connection.close()
        finally:
            self.connection = None
            if self._socket is not None:
                self._socket.close()
                self._socket = None

    def interrupt(self):
        """Wake a blocked send or receive; the inference thread owns WebSocket teardown."""
        self.interrupted.set()
        sock = self._socket
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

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
    localization_revision_ns: int = 0


@dataclass
class _Task:
    request_id: str
    instruction: str
    camera_source: str
    context: dict
    inference_sequence: int = 0


class LightNavNavigation:
    """Serialize ownership and publication, leaving network I/O outside the control lock."""
    def __init__(self, publish, cancel, *, session_factory=LightNavSession, round_sink=None, journal=None,
                 require_localization=True, odometry_source=None, phone_navigation=None):
        self.odometry_source = configured_odometry_source(odometry_source)
        self.require_localization = require_localization
        self.publish = publish
        self.cancel = cancel
        self.session_factory = session_factory
        self.phone_navigation = phone_navigation
        self.round_sink = round_sink
        self.journal = journal
        self.ready = threading.Condition()
        self.motion = threading.Lock()
        self.task = None
        # A newer camera sample may still be ahead of the tracker's latest odometry.
        self.pending_frame = None
        self.curve = None
        self.last_status = {}
        self.receipts = OrderedDict()
        self.notice_history = {}
        self.latest_prediction = {}
        self.unconfirmed_task = None
        self.generation = 0
        self.closed = False
        self.blocked = False
        self.camera_source = "phone"
        self.inference_phase = "idle"
        self.interrupt_episode = None
        self.last_frame_ns = dict.fromkeys(NAVIGATION_CAMERAS, 0)
        self.localization_revision_ns = 0
        self.localization_ready = not require_localization
        self.odom_history_start_ns = 0
        self.odom_history_end_ns = 0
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
            if (self.task is None or source != self.task.camera_source or not self.localization_ready
                    or capture_stamp_ns < self.odom_history_start_ns):
                return False
            self.pending_frame = (capture_stamp_ns, jpeg, frame_timing)
            self.ready.notify_all()
            return True

    def _remember_notice(self, receipt):
        condition = notice_condition(receipt)
        if condition is None:
            return
        request_id = receipt["request_id"]
        events = self.notice_history.get(request_id)
        reason = receipt.get("reason")
        if isinstance(reason, str):
            reason = reason[:256]
        if events is None:
            if condition == "tracking":
                return
            events = self.notice_history[request_id] = deque(maxlen=NOTICE_HISTORY_LIMIT)
        else:
            previous = events[-1]
            if notice_condition(previous) == condition and (condition == "tracking" or previous.get("reason") == reason):
                return
        event = {"id": events[-1]["id"] + 1 if events else 1,
                 "state": receipt["state"], "odometry_source": receipt["odometry_source"]}
        if reason:
            event["reason"] = reason
        events.append(event)

    def _record(self, task, state, **details):
        reply = {"ok": True, "request_id": task.request_id, "state": state, "camera_source": task.camera_source,
                 "odometry_source": self.active_odometry_source, **details}
        self.receipts[task.request_id] = reply
        self.receipts.move_to_end(task.request_id)
        self._remember_notice(reply)
        if len(self.receipts) > 4096:
            expired, _ = self.receipts.popitem(last=False)
            self.notice_history.pop(expired, None)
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
                if self.interrupt_episode:
                    self.interrupt_episode()
            request_id = uuid.uuid4().hex
            context = dict(context)
            if "task_id" in context:
                context["source_task_id"] = context["task_id"]
            context.update(task_started_at_ns=time.time_ns(), task_id=request_id)
            self.camera_source = camera_source
            self.task = _Task(request_id, instruction.strip(), camera_source, context)
            self.inference_phase = "waiting_frame" if self.localization_ready else "waiting_localization"
            self.pending_frame = None
            self.ready.notify_all()
            return self._record(self.task, self.inference_phase, accepted=True)

    def query(self, request_id, *, quiet=False):
        with self.ready:
            latest = self.receipts.get(request_id)
            if latest is None:
                return {"ok": False, "error": "request_id_unknown"}
            reply = latest.copy()
            if quiet:
                reply["notice_events"] = [event.copy() for event in self.notice_history.get(request_id, ())]
            if self.latest_prediction.get("request_id") == request_id:
                reply["prediction"] = self.latest_prediction.copy()
            return reply

    @property
    def active_odometry_source(self):
        return self.odometry_source if self.require_localization or self.localization_revision_ns else None

    def status(self):
        with self.ready:
            source = self.active_odometry_source
            return {"ok": True, "camera_source": self.camera_source, "odometry_source": source,
                    "execution_mode": f"{source}_closed_loop" if source else "inference_only",
                    "inference_phase": self.inference_phase if self.task else "idle",
                    "active_request_id": self.task.request_id if self.task else None,
                    "submitted_request_id": self.curve.request_id if self.curve else None,
                    "latest_capture_stamp_ns": self.last_frame_ns[self.camera_source],
                    "localization_ready": source is not None and self.localization_ready,
                    "localization_revision_ns": self.localization_revision_ns,
                    "latest_prediction": self.latest_prediction.copy(), "tracker": self.last_status.copy()}

    def set_manual_blocked(self, blocked):
        with self.ready:
            self.blocked = bool(blocked)
            self.ready.notify_all()

    def update_localization(self, status):
        # Rejections describe one path. Only tracker heartbeats describe the current odometry.
        revision = status.get("localization_revision_ns")
        ready = status.get("localization_ready")
        begin, end = status.get("odom_history_start_ns"), status.get("odom_history_end_ns")
        if (status.get("accepted") is not True or type(revision) is not int or revision <= 0
                or type(ready) is not bool or type(begin) is not int or type(end) is not int
                or not 0 <= begin <= end or (ready and not begin)):
            return
        with self.ready:
            if revision < self.localization_revision_ns:
                return
            if revision == self.localization_revision_ns and self.localization_ready:
                # A loss of continuity always has a new revision. Ignore a delayed
                # heartbeat from the start of this segment or an older sample range.
                if not ready or end < self.odom_history_end_ns:
                    return
            changed = revision != self.localization_revision_ns or ready != self.localization_ready
            self.localization_revision_ns = revision
            self.localization_ready = ready
            self.odom_history_start_ns, self.odom_history_end_ns = begin, end
            if changed:
                if self.interrupt_episode:
                    self.interrupt_episode()
                self.curve = None
                self.pending_frame = None
                self.latest_prediction = {}
                self.last_status = {}
                if self.task:
                    self.inference_phase = "waiting_frame" if ready else "waiting_localization"
                    self._record(self.task, self.inference_phase, localization_revision_ns=revision,
                                 reason="localization_ready" if ready else status.get("reason", "localization_lost"))
            self.ready.notify_all()

    def _stop(self, reason, expected=None, success_state="stopped", expected_revision=None, capture=0,
              retain_task=False, **details):
        # motion is held by the caller. Never wait for a ROS service under the condition lock.
        guarded_stop = bool(capture and expected_revision)
        with self.ready:
            if expected is not None and self.task is not expected:
                return {"ok": False, "reason": "superseded"}
            if expected_revision is not None and (expected_revision != self.localization_revision_ns or not self.localization_ready):
                return {"ok": False, "reason": "localization_changed"}
            task = self.task or self.unconfirmed_task
            if not guarded_stop and not retain_task:
                self.task = None
                self.pending_frame = None
                if self.interrupt_episode:
                    self.interrupt_episode()
                self.ready.notify_all()
        try:
            reply = self.cancel(expected_revision, capture) if guarded_stop else self.cancel()
            if not isinstance(reply, dict):
                raise RuntimeError("invalid tracker reply")
        except Exception:
            reply = {"stopped": False, "reason": "tracker_cancel_failed"}
        stopped = reply.get("stopped") is True
        with self.ready:
            if guarded_stop and not stopped:
                # A tracker restart can make its service disappear before the first
                # heartbeat from the new process. No conditional stop was delivered.
                if (reply.get("reason") in {"localization_changed", "lightnav_tracker_cancel_unavailable"}
                        or self.localization_revision_ns != expected_revision):
                    return {"ok": False, "reason": "localization_changed"}
            self.task = task if stopped and retain_task else None
            self.pending_frame = None
            self.ready.notify_all()
            if stopped:
                self.curve = None
            self.unconfirmed_task = None if stopped else task
            if task:
                self._record(task, success_state if stopped else "stop_unconfirmed",
                             reason=reason, cancel_reply=reply, **details)
        return {"ok": stopped, "cancelled": stopped, **reply}

    def stop(self, reason):
        with self.motion:
            return self._stop(reason)

    def manual_takeover(self):
        return self.stop("manual_takeover")

    def update_tracker_status(self, status):
        with self.ready:
            if status.get("localization_revision_ns") != self.localization_revision_ns or not self.localization_ready:
                return
            self.last_status = dict(status)
            task = self.task
            reason = status.get("reason")
            if not task:
                return
            if (status.get("request_id") == task.request_id and self.curve is not None
                    and status.get("trajectory_sequence") == self.curve.sequence):
                receipt = self.receipts[task.request_id]
                # An old path can still send healthy heartbeats after a later round failed.
                if receipt.get("sequence", 0) > self.curve.inference_sequence:
                    return
                if receipt.get("reason") == reason and receipt.get("sequence") == self.curve.inference_sequence:
                    return
                if reason in {"trajectory_accepted", "trajectory_replaced", "trajectory_exhausted"}:
                    self._record(task, "waiting_trajectory" if reason == "trajectory_exhausted" else "tracking",
                                 reason=reason, sequence=self.curve.inference_sequence)
                elif reason in {"capture_pose_unavailable", "capture_outside_history", "localization_changed"}:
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

    def _next_frame(self, task, revision, earliest):
        with self.ready:
            while (not self.closed and self.task is task and self.localization_ready
                   and self.localization_revision_ns == revision):
                self.inference_phase = ("waiting_amap" if self.receipts[task.request_id]["state"] == "waiting_amap"
                                        else "waiting_frame")
                wait = earliest - time.monotonic()
                if wait <= 0 and self.pending_frame is not None:
                    selected, self.pending_frame = self.pending_frame, None
                    if selected[0] >= self.odom_history_start_ns:
                        self.inference_phase = "predicting"
                        return selected
                self.ready.wait(timeout=wait if wait > 0 else None)
        return None

    def _wait_for_amap(self, task, revision, reason, guidance):
        # Caller owns motion. Keep the request but discard its remaining path.
        with self.ready:
            if self.task is not task or self.closed or self.blocked:
                return "discarded"
            if not self.localization_ready or self.localization_revision_ns != revision:
                return "discarded_localization"
            receipt = self.receipts[task.request_id]
            if receipt["state"] == "waiting_amap" and self.curve is None:
                if receipt.get("reason") != reason:
                    self._record(task, "waiting_amap", reason=reason, amap_guidance=guidance,
                                 cancel_reply=receipt.get("cancel_reply"))
                self.inference_phase = "waiting_amap"
                return "waiting_amap"
        reply = self._stop(reason, expected=task, expected_revision=revision, success_state="waiting_amap",
                           retain_task=True, amap_guidance=guidance)
        return "waiting_amap" if reply["ok"] else reply.get("reason", "stop_unconfirmed")

    def _commit(self, task, revision, seq, capture, prediction, *, required_guidance=None):
        # Infer from the newest image while its timestamp enters odometry history.
        # A fast reply can wait for one tracker heartbeat without holding motion.
        with self.ready:
            if (revision and capture > self.odom_history_end_ns
                    and self.task is task and self.localization_revision_ns == revision):
                self.inference_phase = "waiting_capture_pose"
                self.ready.wait_for(lambda: capture <= self.odom_history_end_ns or self.task is not task
                                    or self.closed or self.blocked or not self.localization_ready
                                    or self.localization_revision_ns != revision, timeout=TRACKER_HEARTBEAT_S)
        with self.motion:
            with self.ready:
                if self.task is not task or self.blocked or self.closed:
                    return "discarded"
                if not self.localization_ready or revision != self.localization_revision_ns:
                    return "discarded_localization"
                if capture < self.odom_history_start_ns:
                    self._record(task, "waiting_trajectory", sequence=seq, reason="capture_outside_history")
                    return "discarded_localization"
                if revision and capture > self.odom_history_end_ns:
                    self._record(task, "waiting_trajectory", sequence=seq, reason="capture_pose_unavailable")
                    return "discarded_unbracketed_capture"
                if not prediction.stop:
                    self.generation += 1
                    curve = LightNavTrajectory(task.request_id, self.generation, seq, capture,
                                               prediction.waypoints, prediction.waypoint_dt_s,
                                               task.context["task_started_at_ns"], revision)
                    self.publish(curve)
                    self.curve = curve
                    self._record(task, "submitted", sequence=seq, generation=self.generation)
                    return "published"
            if required_guidance is not None:
                return self._wait_for_amap(task, revision, "amap_model_stop", required_guidance)
            reply = self._stop("model_stop", expected=task, success_state="completed",
                               expected_revision=revision, capture=capture)
            if reply.get("reason") == "localization_changed":
                return "discarded_localization"
            return "model_stop" if reply["ok"] else "stop_unconfirmed"

    def _episode(self, task, revision, transport):
        camera_model = NAVIGATION_CAMERAS[task.camera_source]
        with ExitStack() as connections:
            session = None
            model_sequence = 0
            next_tick = 0.0
            while True:
                frame = self._next_frame(task, revision, next_tick)
                if frame is None:
                    return
                capture, jpeg, frame_timing = frame
                target = task.context.get("amap_target_request_id")
                use_amap = amap_switch.enabled()
                instruction, guidance = instruction_with_amap(
                    task.instruction, use_amap, self.phone_navigation, target,
                    include_task=task.inference_sequence == 0,
                )
                required = bool(use_amap and target)
                if required and not guidance["applied"]:
                    with self.motion:
                        if guidance.get("arrival_confirmed"):
                            self._stop("amap_arrived", expected=task, expected_revision=revision,
                                       success_state="completed", amap_guidance=guidance)
                            return
                        self._wait_for_amap(task, revision, guidance["state"], guidance)
                    # A location gap can outlast the server's idle timeout. Keep the task
                    # locally and open a fresh model episode only when the route is usable.
                    if session is not None:
                        return
                    next_tick = time.monotonic() + TRACKER_HEARTBEAT_S
                    continue
                if session is None:
                    session = connections.enter_context(transport)
                next_tick = time.monotonic() + session.waypoint_dt_s
                task.inference_sequence += 1
                seq = task.inference_sequence
                model_sequence += 1
                sent_ns = time.time_ns()
                record = dict(task.context, request_id=task.request_id, seq=seq, inference_sequence=seq,
                              model_sequence=model_sequence, localization_revision_ns=revision,
                              odometry_source=self.odometry_source if revision else None,
                              camera_source=task.camera_source, camera_model=camera_model,
                              task_instruction=task.instruction, instruction=instruction, amap_guidance=guidance,
                              capture_stamp_ns=capture, sent_ns=sent_ns, jpeg_bytes=len(jpeg),
                              pointing=None, visible=None, stop=None, waypoints=[], frame_timing=frame_timing)
                try:
                    prediction = session.predict(instruction, model_sequence, jpeg)
                    record.update(prediction.response_metadata, seq=seq, received_ns=time.time_ns(), stop=prediction.stop,
                                  waypoint_dt_s=prediction.waypoint_dt_s,
                                  waypoints=[[p.x, p.y, p.yaw] for p in prediction.waypoints])
                    record["outcome"] = self._commit(task, revision, seq, capture, prediction,
                                                     required_guidance=guidance if required else None)
                    with self.ready:
                        if (record["outcome"] in {"published", "model_stop", "waiting_amap"}
                                and self.localization_revision_ns == revision
                                and (self.task is task or (self.task is None and record["outcome"] == "model_stop"))):
                            self.latest_prediction = {k: record[k] for k in ("request_id", "seq", "stop", "camera_source",
                                                      "capture_stamp_ns", "waypoint_dt_s", "waypoints")}
                except ModelReplyError as exc:
                    record.update(outcome="prediction_failed", error=str(exc))
                    with self.ready:
                        if not self.localization_ready or self.localization_revision_ns != revision:
                            record["outcome"] = "discarded_localization"
                        elif self.task is task:
                            self._record(task, "waiting_trajectory", sequence=seq, reason=str(exc))
                except (TimeoutError, socket.timeout) as exc:
                    record.update(outcome="inference_timeout", error=type(exc).__name__)
                    raise
                except Exception as exc:
                    with self.ready:
                        if self.task is not task or self.closed:
                            outcome = "discarded"
                        elif self.localization_revision_ns != revision or not self.localization_ready:
                            outcome = "discarded_localization"
                        else:
                            outcome = _retry_reason(exc) or "episode_interrupted"
                    record.update(outcome=outcome, error=type(exc).__name__)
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
                self.ready.wait_for(lambda: self.closed or (self.task is not None and self.localization_ready))
                if self.closed:
                    return
                task = self.task
                revision = self.localization_revision_ns
            try:
                session = self.session_factory(camera=NAVIGATION_CAMERAS[task.camera_source])
                with self.ready:
                    if self.task is not task or not self.localization_ready or self.localization_revision_ns != revision:
                        continue
                    self.interrupt_episode = getattr(session, "interrupt", None)
                self._episode(task, revision, session)
            except Exception as exc:
                reason = _retry_reason(exc)
                if reason is None:
                    with self.motion:
                        self._stop("episode_interrupted:" + type(exc).__name__, expected=task,
                                   success_state="interrupted", expected_revision=revision)
                    continue
                # A new socket and model episode consume the newest frame, even when
                # the failed upload reached the server and only its reply was lost.
                with self.ready:
                    if self.task is task and self.localization_ready and self.localization_revision_ns == revision:
                        self.inference_phase = "reconnecting"
                        self._record(task, "waiting_frame", sequence=task.inference_sequence,
                                     reason=reason, error_type=type(exc).__name__)
                        self.ready.wait_for(lambda: self.closed or self.task is not task
                                           or self.localization_revision_ns != revision, timeout=0.5)
            finally:
                with self.ready:
                    self.interrupt_episode = None
