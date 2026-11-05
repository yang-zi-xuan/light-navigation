from __future__ import annotations
import fcntl
import json
import math
import os
import threading
import time

# Unitree wireless-controller masks. L2 and R2 are the deployment e-stop pair.
L2_MASK = 0x20
R2_MASK = 0x10
ESTOP_MASK = L2_MASK | R2_MASK

STEP_DURATION_MIN_S = 1.0
STEP_DURATION_MAX_S = 60.0


def clamp_command(lx, ly, rx, duration_s, axis_limit=1.0, duration_min=STEP_DURATION_MIN_S, duration_max=STEP_DURATION_MAX_S):
    values = [float(lx), float(ly), float(rx), float(duration_s)]
    if not all(math.isfinite(value) for value in values):
        raise ValueError("non-finite stick command")
    if axis_limit <= 0 or duration_min <= 0 or duration_max < duration_min:
        raise ValueError("invalid stick limits")
    axes = [max(-axis_limit, min(axis_limit, value)) for value in values[:3]]
    duration = max(duration_min, min(duration_max, values[3]))
    return axes[0], axes[1], axes[2], duration


def _fresh(record, limit_ms):
    if not isinstance(record, dict) or "error" in record:
        return False
    try:
        age = float(record.get("age_ms", 1e9))
    except (TypeError, ValueError):
        return False
    return math.isfinite(age) and age <= limit_ms


def remote_blocks(joystick, deadband=0.15, stale_ms=200.0):
    """Return a refusal code when the real remote is actually commanding.

    The wireless controller latches and often publishes only on change, so a
    missing or old sample with the stick centered is not an override.
    stale_ms is retained for callers and does not by itself reject a step.
    """
    del stale_ms
    if not isinstance(joystick, dict) or "error" in joystick:
        return None
    try:
        mask = int(joystick.get("buttons_mask") or 0)
    except (TypeError, ValueError):
        return "remote_unavailable"
    if mask & ESTOP_MASK:
        return "estop"
    if mask:
        return "remote_buttons"
    axes = joystick.get("axes") if isinstance(joystick.get("axes"), dict) else {}
    for name in ("lx", "ly", "rx", "ry"):
        try:
            value = float(axes.get(name, 0.0))
        except (TypeError, ValueError):
            return "remote_unavailable"
        if not math.isfinite(value):
            return "remote_unavailable"
        if abs(value) > deadband:
            return "remote_override"
    return None


def sensors_block(phone, cloud, phone_limit_ms, cloud_limit_ms=500.0, color=None, color_limit_ms=None):
    """Require Livox and at least one fresh color image.

    color=None keeps the phone-only check. A provided color record lets a live
    RealSense RGB stream stand in for a missing phone frame.
    """
    limit = phone_limit_ms if color_limit_ms is None else color_limit_ms
    phone_ok = _fresh(phone, phone_limit_ms)
    color_ok = color is not None and _fresh(color, limit)
    if not phone_ok and not color_ok:
        return "phone_stale" if color is None else "image_stale"
    if not _fresh(cloud, cloud_limit_ms):
        return "livox_stale"
    return None


def command_json(seq, lx, ly, rx, duration_s):
    """Model output. Duration stays on this message and never goes to the controller."""
    return json.dumps(
        {"seq": int(seq), "lx": float(lx), "ly": float(ly), "rx": float(rx), "duration_s": float(duration_s)},
        separators=(",", ":"),
    )


def parse_command_json(text):
    data = json.loads(text)
    if not isinstance(data, dict):
        raise ValueError("command must be an object")
    seq = int(data["seq"])
    lx, ly, rx = float(data["lx"]), float(data["ly"]), float(data["rx"])
    duration_s = float(data["duration_s"])
    if not all(math.isfinite(value) for value in (lx, ly, rx, duration_s)):
        raise ValueError("non-finite command")
    return seq, lx, ly, rx, duration_s


class VlnLatch:
    """One stick sample held until its deadline, then zeros."""

    def __init__(self):
        self._lock = threading.Lock()
        self.lx = 0.0
        self.ly = 0.0
        self.rx = 0.0
        self.until = 0.0
        self.seq = 0
        self.duration_s = 0.0

    def adopt(self, seq, lx, ly, rx, duration_s, now=None):
        """Apply a command read from the model topic. Older seq values are ignored."""
        now = time.monotonic() if now is None else now
        with self._lock:
            if int(seq) <= self.seq:
                return False
            self.seq = int(seq)
            if float(duration_s) <= 0:
                self.lx = self.ly = self.rx = 0.0
                self.duration_s = 0.0
                self.until = 0.0
                return True
            self.lx, self.ly, self.rx = float(lx), float(ly), float(rx)
            self.duration_s = float(duration_s)
            self.until = now + float(duration_s)
            return True

    def stop(self):
        with self._lock:
            self.seq += 1
            self.lx = self.ly = self.rx = 0.0
            self.duration_s = 0.0
            self.until = 0.0
            return self.seq

    def sample(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            if now < self.until:
                return self.lx, self.ly, self.rx, True
            return 0.0, 0.0, 0.0, False

    def status(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            active = now < self.until
            lx, ly, rx = (self.lx, self.ly, self.rx) if active else (0.0, 0.0, 0.0)
            remaining = max(0.0, self.until - now)
            return {"seq": self.seq, "lx": lx, "ly": ly, "rx": rx, "active": active,
                    "remaining_s": remaining, "duration_s": self.duration_s,
                    "deadline_monotonic_s": self.until}


def accept_step(lx, ly, rx, duration_s, joystick, phone, cloud, phone_limit_ms=2500.0, axis_limit=1.0, duration_min=STEP_DURATION_MIN_S, duration_max=STEP_DURATION_MAX_S, color=None, color_limit_ms=None):
    blocked = remote_blocks(joystick)
    if blocked:
        return {"ok": False, "accepted": False, "error": blocked}
    command_error = None
    try:
        command = clamp_command(
            lx, ly, rx, duration_s, axis_limit, duration_min, duration_max)
    except (TypeError, ValueError) as exc:
        command = None
        command_error = str(exc)
    # A validated, exactly zero command only holds the chassis still while the
    # gimbal observes. Tiny nonzero axes and malformed commands keep the normal
    # freshness checks, including their existing refusal precedence.
    stationary = command is not None and all(axis == 0.0 for axis in command[:3])
    if not stationary:
        sensed = sensors_block(phone, cloud, phone_limit_ms, color=color, color_limit_ms=color_limit_ms)
        if sensed:
            return {"ok": False, "accepted": False, "error": sensed}
    if command_error is not None:
        return {"ok": False, "accepted": False, "error": command_error}
    clamped_lx, clamped_ly, clamped_rx, duration = command
    return {
        "ok": True, "accepted": True,
        "lx": clamped_lx, "ly": clamped_ly, "rx": clamped_rx, "duration_s": duration,
        "command_topic": os.getenv("VLN_COMMAND_TOPIC", "/vln/command"),
        "stick_topic": os.getenv("VLN_STICK_TOPIC", "/vln/stick"),
    }


class StickGate(threading.Thread):
    """Read /vln/command and repeat only lx, ly, rx at the controller rate."""

    def __init__(self, publish, period_s=0.02):
        super().__init__(name="vln-stick-gate", daemon=True)
        self._publish = publish
        self._period = period_s
        self._latch = VlnLatch()
        self._stop_event = threading.Event()

    def handle_text(self, text, now=None):
        try:
            seq, lx, ly, rx, duration_s = parse_command_json(text)
        except (TypeError, ValueError, KeyError, json.JSONDecodeError):
            return False
        return self._latch.adopt(seq, lx, ly, rx, duration_s, now=now)

    def status(self, now=None):
        return self._latch.status(now)

    def run(self):
        next_tick = time.monotonic()
        while not self._stop_event.is_set():
            try:
                self._emit()
            except Exception:
                pass
            next_tick += self._period
            delay = next_tick - time.monotonic()
            if delay < 0:
                next_tick = time.monotonic()
                delay = self._period
            self._stop_event.wait(delay)

    def close(self):
        self._stop_event.set()

    def _emit(self):
        lx, ly, rx, _active = self._latch.sample()
        self._publish(lx, ly, rx)


def bridge_request(payload, endpoint=None, timeout_ms=1000):
    import zmq
    target = endpoint or os.getenv("VLN_SENSOR_BRIDGE_ENDPOINT", "ipc:///tmp/vln_sensor_bridge.sock")
    context = zmq.Context.instance()
    sock = context.socket(zmq.REQ)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.SNDTIMEO, 250)
    sock.setsockopt(zmq.RCVTIMEO, timeout_ms)
    sock.connect(target)
    try:
        sock.send_string(json.dumps(payload, separators=(",", ":")))
        return json.loads(sock.recv_string())
    except zmq.Again:
        return {"ok": False, "accepted": False, "error": "bridge_unavailable"}
    finally:
        sock.close(0)


def release_stick(endpoint=None):
    return bridge_request({"op": "stop"}, endpoint=endpoint, timeout_ms=500)


def stick_lock_path(topic: str | None = None) -> str:
    configured = os.getenv("VLN_STICK_LOCK")
    if configured:
        return configured
    raw = topic or os.getenv("VLN_STICK_TOPIC", "/vln/stick")
    safe = "".join(ch if ch.isalnum() else "_" for ch in raw).strip("_") or "stick"
    return f"/tmp/vln_stick_publisher_{os.getuid()}_{safe}.lock"


def bridge_process_pids() -> list[int]:
    """Other live ros_sensor_bridge processes. Each one publishes /vln/stick."""
    me = os.getpid()
    needle = b"agent_harness.ros_sensor_bridge"
    found: list[int] = []
    try:
        names = os.listdir("/proc")
    except OSError:
        return found
    for name in names:
        if not name.isdigit():
            continue
        pid = int(name)
        if pid == me:
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as handle:
                raw = handle.read()
        except OSError:
            continue
        if needle in raw:
            found.append(pid)
    return found


def _pid_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    try:
        with open(f"/proc/{pid}/stat", "rb") as handle:
            stat = handle.read()
    except OSError:
        return False
    # The command field is wrapped in parentheses and may contain spaces.
    end = stat.rfind(b")")
    if end < 0 or end + 2 >= len(stat):
        return False
    return stat[end + 2:end + 3] not in (b"Z", b"X")


def claim_stick_publisher(lock_path: str | None = None, *, list_bridges=None, timeout_s: float = 3.0) -> int:
    """Claim a publisher lock without terminating or replacing another bridge.

    ``timeout_s`` remains accepted for old callers. Ownership conflicts are
    immediate errors; changing the active backend is an operator action.
    """
    del timeout_s
    path = lock_path or stick_lock_path()
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    fd = os.open(path, os.O_CREAT | os.O_RDWR | getattr(os, "O_NOFOLLOW", 0), 0o600)
    discover = bridge_process_pids if list_bridges is None else list_bridges
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError(f"stick publisher lock busy: {path}") from exc
        others = [pid for pid in discover() if pid != os.getpid() and _pid_alive(pid)]
        if others:
            raise RuntimeError(f"other sensor bridges already running: {others}")
        os.ftruncate(fd, 0)
        os.lseek(fd, 0, os.SEEK_SET)
        os.write(fd, f"{os.getpid()}\n".encode())
        os.fsync(fd)
    except Exception:
        os.close(fd)
        raise
    return fd
