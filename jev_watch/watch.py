#!/usr/bin/env python3
"""Jev watcher: ask fixed questions about each new forward camera frame.

A read-only sidecar. It takes the newest phone frame from the running sensor
bridge, asks TypeSafe Jev the questions in questions.py, and publishes the
probabilities to a small state file and a session log. It never sends a motion
command; the radar stack keeps planning, avoiding and tracking on its own.

  watch.py                 watch the live bridge until stopped
  watch.py --once          ask about the current frame and print the answers
  watch.py --replay DIR    ask about recorded .jpg frames instead of the bridge
  watch.py --status        print the published state and how old its answer is
"""
from __future__ import annotations

import argparse
import base64
import fcntl
import io
import json
import math
import os
import signal
import statistics
import sys
import threading
import time
from pathlib import Path

from jev_client import DEFAULT_MODEL, JevClient, JevError, load_key, resolve_proxy
from questions import QUESTIONS, VERSION
from state_file import HEARTBEAT_S, SCHEMA, default_state_dir, read_state, write_state

DEFAULT_ENDPOINT = "ipc:///tmp/longan_codex_bridge.sock"
RUNTIME_DIR = Path(__file__).resolve().parents[1] / ".runtime" / "jev_watch"

# How soon to look at the bridge again when there is nothing to send. Every
# look is one bridge request, and the bridge journals each request, so these
# stay as slow as the job allows instead of spinning on the socket.
DUPLICATE_POLL_S = 0.25   # moving, and the camera has not produced a new frame yet
IDLE_POLL_S = 1.0         # standing still: only watching for motion to start
NO_FRAME_POLL_S = 1.0     # the camera is not publishing


class BridgeFrames:
    """Newest phone frame from the sensor bridge, one cache read per call."""

    def __init__(self, endpoint, timeout_ms=1500):
        self.endpoint, self.timeout_ms = endpoint, timeout_ms

    def latest(self):
        import zmq
        # A REQ socket is unusable after a timeout, so each read gets its own.
        socket = zmq.Context.instance().socket(zmq.REQ)
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt(zmq.SNDTIMEO, 250)
        socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)
        socket.connect(self.endpoint)
        try:
            socket.send_string("phone_image")
            reply = json.loads(socket.recv_string())
        except zmq.Again:
            return {"ok": False, "error": "bridge_unavailable"}
        except (zmq.ZMQError, ValueError) as exc:
            return {"ok": False, "error": "bridge_error:" + type(exc).__name__}
        finally:
            socket.close(0)
        encoded = reply.get("jpeg_base64") if isinstance(reply, dict) else None
        if not encoded or not reply.get("ok"):
            error = reply.get("error") if isinstance(reply, dict) else None
            return {"ok": False, "error": str(error or "no_image")}
        # When the bridge received the frame, on the clock this process shares
        # with it. The camera took the picture slightly earlier.
        received = reply.get("receive_time_ns")
        if isinstance(received, bool) or not isinstance(received, int):
            received = time.monotonic_ns()
        return {"ok": True, "jpeg": base64.b64decode(encoded), "frame_id": received,
                "received_ns": received, "pose": reply.get("robot_pose")}


class ReplayFrames:
    """Recorded frames in name order, each handed out once as if just received."""

    def __init__(self, paths, clock_ns=time.monotonic_ns):
        self.paths, self.clock_ns, self.index = list(paths), clock_ns, 0

    def latest(self):
        if self.index >= len(self.paths):
            return {"ok": False, "error": "replay_finished", "finished": True}
        path = self.paths[self.index]
        self.index += 1
        return {"ok": True, "jpeg": path.read_bytes(), "frame_id": str(path),
                "received_ns": self.clock_ns(), "pose": None, "source": str(path)}


class MotionGate:
    """Whether the robot is moving, judged from the poses attached to frames.

    True or False once two poses a second apart are known; None while the radar
    gives no pose, which callers treat as moving because a robot under direct
    control (stairs, radar offline) has no pose either.
    """

    def __init__(self, speed_m_s=0.05, yaw_rate_deg_s=5.0, baseline_s=1.0, hold_s=3.0):
        self.speed_m_s, self.yaw_rate_deg_s = speed_m_s, yaw_rate_deg_s
        self.baseline_s, self.hold_s = baseline_s, hold_s
        self.anchor = None
        self.known = False
        self.moving_until = -math.inf

    def update(self, pose, received_ns):
        usable = (isinstance(pose, dict) and pose.get("available")
                  and all(isinstance(pose.get(key), (int, float)) for key in ("x", "y", "yaw")))
        if not usable:
            self.anchor, self.known = None, False
            return None
        now = received_ns / 1e9
        sample = (now, float(pose["x"]), float(pose["y"]), float(pose["yaw"]), pose.get("map_session_id"))
        if self.anchor is None or self.anchor[4] != sample[4]:
            # A new map session moves the origin; a jump across it is not travel.
            self.anchor = sample
        elif now - self.anchor[0] >= self.baseline_s:
            elapsed = now - self.anchor[0]
            distance = math.hypot(sample[1] - self.anchor[1], sample[2] - self.anchor[2])
            turned = abs(math.degrees(math.atan2(math.sin(sample[3] - self.anchor[3]),
                                                 math.cos(sample[3] - self.anchor[3]))))
            if distance / elapsed > self.speed_m_s or turned / elapsed > self.yaw_rate_deg_s:
                self.moving_until = now + self.hold_s
            self.anchor, self.known = sample, True
        return now < self.moving_until if self.known else None


def fit_width(jpeg, max_width):
    """The JPEG itself, or a narrower re-encode when it is wider than max_width."""
    if not max_width:
        return jpeg
    from PIL import Image
    with Image.open(io.BytesIO(jpeg)) as image:
        if image.width <= max_width:
            return jpeg
        image = image.convert("RGB").resize((max_width, round(image.height * max_width / image.width)))
        buffer = io.BytesIO()
        image.save(buffer, "JPEG", quality=80)
        return buffer.getvalue()


class Recorder:
    """Publishes the state file and keeps the session log and the asked frames."""

    def __init__(self, state_path=None, session_dir=None, save_frames=True,
                 clock_ns=time.monotonic_ns, wall=time.time, out=sys.stderr):
        self.state_path, self.session_dir, self.save_frames = state_path, session_dir, save_frames
        self.clock_ns, self.wall, self.out = clock_ns, wall, out
        self.seq = self.failed = 0
        self.latencies = []
        self._log_file = None
        self._published_ns = 0
        self._summary_ns = clock_ns()
        self._summary_seq = self._summary_failed = 0
        self.document = {"schema": SCHEMA, "pid": os.getpid(), "started_unix": round(wall(), 3),
                         "status": "starting", "detail": None, "moving": None, "question_set": VERSION,
                         "last": None, "failures": {"consecutive": 0, "last_error": None}}
        if session_dir is not None:
            session_dir.mkdir(parents=True, exist_ok=True)
            if save_frames:
                (session_dir / "frames").mkdir(exist_ok=True)
            self._log_file = open(session_dir / "answers.jsonl", "a", encoding="utf-8", buffering=1)
        self._publish()

    def _publish(self):
        self._published_ns = self.clock_ns()
        self.document["updated_monotonic_ns"] = self._published_ns
        self.document["updated_unix"] = round(self.wall(), 3)
        if self.state_path is not None:
            write_state(self.state_path, self.document)

    def _log(self, event, **fields):
        if self._log_file is not None:
            self._log_file.write(json.dumps({"t": round(self.wall(), 3), "event": event, **fields},
                                            ensure_ascii=False, separators=(",", ":")) + "\n")

    def heartbeat(self):
        """Rewrite the file now and then, so readers can tell the watcher is alive."""
        if self.clock_ns() - self._published_ns >= HEARTBEAT_S * 1e9:
            self._publish()

    def status(self, status, detail=None):
        if (status, detail) == (self.document["status"], self.document["detail"]):
            return
        self.document["status"], self.document["detail"] = status, detail
        self._log("status", status=status, detail=detail)
        print("[jev] {}{}".format(status, ": " + detail if detail else ""), file=self.out, flush=True)
        self._publish()

    def answer(self, frame, result, moving, jpeg):
        self.seq += 1
        answered_ns = self.clock_ns()
        latency_ms = round(result["latency_s"] * 1000)
        self.latencies.append(result["latency_s"])
        pose = frame.get("pose") if isinstance(frame.get("pose"), dict) and frame["pose"].get("available") else None
        self.document.update(moving=moving, failures={"consecutive": 0, "last_error": None}, last={
            "seq": self.seq, "model": result.get("model"), "answers": result["answers"],
            "frame_received_monotonic_ns": frame["received_ns"], "answered_monotonic_ns": answered_ns,
            "latency_ms": latency_ms, "robot_pose": pose})
        reference = frame.get("source")
        if reference is None and self.save_frames and self.session_dir is not None:
            reference = "frames/{:06d}.jpg".format(self.seq)
            (self.session_dir / reference).write_bytes(jpeg)
        self._log("answer", seq=self.seq, answers=result["answers"], latency_ms=latency_ms,
                  frame_age_ms=round((answered_ns - frame["received_ns"]) / 1e6), moving=moving,
                  pose=pose and {key: pose.get(key) for key in ("x", "y", "yaw_deg")},
                  tokens=result.get("input_tokens"), bytes=len(jpeg), frame=reference)
        self.status("watching")
        self._publish()
        self._summarize()

    def failure(self, error, consecutive, frame, jpeg):
        self.failed += 1
        described = {"kind": error.kind, "status": error.status, "detail": error.detail[:200]}
        self.document["failures"] = {"consecutive": consecutive, "last_error": described}
        # Which picture it was matters when the API refuses the image itself.
        self._log("error", consecutive=consecutive, bytes=len(jpeg), frame=frame.get("source"), **described)
        if error.kind == "auth":
            self.status("stopped", "api key refused (HTTP {})".format(error.status))
        elif consecutive >= 3:
            self.status("degraded", "{} (HTTP {})".format(error.kind, error.status) if error.status else error.kind)
        self._publish()
        self._summarize()

    def _summarize(self, period_s=30.0):
        now = self.clock_ns()
        if now - self._summary_ns < period_s * 1e9:
            return
        answered, failed = self.seq - self._summary_seq, self.failed - self._summary_failed
        recent = self.latencies[-answered:] if answered else []
        print("[jev] last {:.0f}s: {} answered, {} failed{}".format(
            (now - self._summary_ns) / 1e9, answered, failed,
            ", median {:.2f}s".format(statistics.median(recent)) if recent else ""), file=self.out, flush=True)
        self._summary_ns, self._summary_seq, self._summary_failed = now, self.seq, self.failed

    def summary(self):
        result = {"answered": self.seq, "failed": self.failed}
        if self.latencies:
            ordered = sorted(self.latencies)
            result.update(latency_p50_s=round(statistics.median(ordered), 3),
                          latency_p90_s=round(ordered[min(len(ordered) - 1, int(0.9 * len(ordered)))], 3))
        if self.session_dir is not None:
            result["session"] = str(self.session_dir)
        return result

    def close(self):
        if self.document["status"] != "stopped":
            self.status("stopped")
        if self._log_file is not None:
            self._log_file.close()
            self._log_file = None


class Watcher:
    """Send each new frame once: every frame while moving, rarely while standing."""

    def __init__(self, frames, client, recorder, *, interval_s=0.0, idle_interval_s=5.0, max_width=0,
                 clock=time.monotonic, sleep=time.sleep, stopped=lambda: False, motion=None):
        self.frames, self.client, self.recorder = frames, client, recorder
        self.interval_s, self.idle_interval_s, self.max_width = interval_s, idle_interval_s, max_width
        self.clock, self.sleep, self.stopped = clock, sleep, stopped
        self.motion = motion or MotionGate()
        self.last_frame_id = None
        self.last_sent = self.retry_at = -math.inf
        self.failures = 0
        self.exit_code = 0

    def run(self):
        while not self.stopped():
            wait = self.step()
            if wait is None:
                break
            if wait > 0:
                self.sleep(wait)
        return self.exit_code

    def step(self):
        """Handle the newest frame; seconds to wait before the next look, None to end."""
        self.recorder.heartbeat()
        now = self.clock()
        if now < self.retry_at:
            # Backing off after a failure: leave the bridge alone meanwhile.
            return self.retry_at - now
        frame = self.frames.latest()
        if frame.get("finished"):
            return None
        if not frame["ok"]:
            self.recorder.status("no_frame", frame.get("error"))
            return NO_FRAME_POLL_S
        if self.recorder.document["status"] in ("starting", "no_frame"):
            self.recorder.status("watching")
        moving = self.motion.update(frame.get("pose"), frame["received_ns"])
        active = moving is not False
        poll = DUPLICATE_POLL_S if active else IDLE_POLL_S
        if frame["frame_id"] == self.last_frame_id:
            return poll
        due = self.last_sent + (self.interval_s if active else self.idle_interval_s)
        if now < due:
            # Not asking yet, but keep looking so that motion starting is noticed.
            return min(due - now, poll)
        # A frame is asked about once. After a failure the next look takes a
        # newer frame rather than repeating a question about a stale one.
        self.last_frame_id, self.last_sent = frame["frame_id"], now
        jpeg = fit_width(frame["jpeg"], self.max_width)
        try:
            result = self.client.ask(jpeg, QUESTIONS)
        except JevError as error:
            self.failures += 1
            self.recorder.failure(error, self.failures, frame, jpeg)
            if error.kind == "auth":
                self.exit_code = 3
                return None
            # "rejected" means this program's request is wrong; slow right down.
            ceiling = 30.0 if error.kind == "rejected" else 5.0
            delay = min(ceiling, 0.5 * 2 ** (self.failures - 1))
            if error.retry_after is not None:
                delay = min(ceiling, max(delay, error.retry_after))
            self.retry_at = self.clock() + delay
            return 0
        self.failures = 0
        self.recorder.answer(frame, result, moving, jpeg)
        return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--once", action="store_true", help="ask about the current frame, print, exit")
    parser.add_argument("--replay", type=Path, metavar="DIR", help="use recorded .jpg frames instead of the bridge")
    parser.add_argument("-n", type=int, default=0, help="with --replay: at most this many frames, spread evenly")
    parser.add_argument("--status", action="store_true", help="print the published state and exit")
    parser.add_argument("--interval", type=float, default=0.0,
                        help="least seconds between questions while moving (default 0: every new frame)")
    parser.add_argument("--idle-interval", type=float, default=5.0,
                        help="seconds between questions while standing still (default 5)")
    parser.add_argument("--max-width", type=int, default=0, help="shrink wider frames to this width (default 0: as is)")
    parser.add_argument("--timeout", type=float, default=2.5, help="seconds to wait on the API (default 2.5)")
    parser.add_argument("--model", default=DEFAULT_MODEL)
    parser.add_argument("--no-frames", action="store_true", help="do not keep the asked frames next to the log")
    parser.add_argument("--endpoint", default=os.environ.get("VLN_SENSOR_BRIDGE_ENDPOINT", DEFAULT_ENDPOINT))
    args = parser.parse_args(argv)

    state_dir = default_state_dir()
    state_path = state_dir / "latest.json"
    if args.status:
        document = read_state(state_path) or {"running": False, "detail": "no watcher has published a state"}
        print(json.dumps(document, ensure_ascii=False, indent=2))
        return 0 if document["running"] else 1

    key = load_key()
    if not key:
        print("No TypeSafe key: set TYPESAFE_API_KEY or put it in ~/.config/typesafe/api_key (chmod 600).",
              file=sys.stderr)
        return 2
    try:
        proxy = resolve_proxy()
    except ValueError as exc:
        print(str(exc), file=sys.stderr)
        return 2
    client = JevClient(key, args.model, proxy, args.timeout)

    if args.once:
        frame = BridgeFrames(args.endpoint).latest()
        if not frame["ok"]:
            print(json.dumps({"ok": False, "error": frame["error"]}))
            return 1
        try:
            result = client.ask(fit_width(frame["jpeg"], args.max_width), QUESTIONS)
        except JevError as error:
            print(json.dumps({"ok": False, "error": error.kind, "status": error.status, "detail": error.detail[:200]}))
            return 1
        finally:
            client.close()
        result["latency_s"] = round(result["latency_s"], 3)
        print(json.dumps({"ok": True, "question_set": VERSION, **result}, ensure_ascii=False))
        return 0

    session_dir = RUNTIME_DIR / time.strftime("%Y-%m-%d_%H-%M-%S")
    lock = None
    if args.replay:
        # Absolute, so the log still points at the frames from any directory.
        paths = sorted(args.replay.resolve().glob("*.jpg"))
        if args.n and len(paths) > args.n:
            paths = paths[::len(paths) // args.n][:args.n]
        if not paths:
            print("No .jpg frames in {}".format(args.replay), file=sys.stderr)
            return 2
        frames = ReplayFrames(paths)
        # A replay must not overwrite what a live watcher is publishing.
        session_dir = session_dir.with_name(session_dir.name + "_replay")
        state_path = session_dir / "latest.json"
    else:
        state_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        lock = open(state_dir / "watch.lock", "w")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            print("A Jev watcher is already running; see --status.", file=sys.stderr)
            return 73
        frames = BridgeFrames(args.endpoint)

    stop = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())
    recorder = Recorder(state_path, session_dir, save_frames=not args.no_frames)
    print("[jev] {} via {}; session {}".format(args.model, proxy or "direct", session_dir), file=sys.stderr, flush=True)
    watcher = Watcher(frames, client, recorder, interval_s=args.interval, idle_interval_s=args.idle_interval,
                      max_width=args.max_width, sleep=stop.wait, stopped=stop.is_set)
    try:
        return watcher.run()
    finally:
        client.close()
        recorder.close()
        print(json.dumps(recorder.summary(), ensure_ascii=False), flush=True)


if __name__ == "__main__":
    sys.exit(main())
