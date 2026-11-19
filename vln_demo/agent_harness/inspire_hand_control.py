"""Independent RH56 finger controller; no locomotion, arm SDK, ROS or DDS imports.

RH56DFQ identity comes from the operator's label. A successful RH56 register
exchange establishes protocol compatibility, not the firmware revision.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import fcntl
from functools import wraps
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import threading
import time

from .inspire_hand_protocol import InspireHandError, InspireHandProtocol, SerialTransport


FINGER_ORDER = ["pinky", "ring", "middle", "index", "thumb_bend", "thumb_rotation"]
MAX_MOVE_DELTA = 200
ARRIVAL_TOLERANCE = 20
MAX_TEMPERATURE_C = 60
REQUEST_ID = re.compile(r"^[A-Za-z0-9_-]{1,80}$")


def failure(error, **extra):
    return {"ok": False, "accepted": False, "error": error,
            "dispatched": False, "outcome_unknown": False, **extra}


def _operation(method):
    """Keep the receipt journal alive until all callers finish their final save."""
    @wraps(method)
    def call(self, *args, **kwargs):
        with self._condition:
            if self._closed:
                return failure("controller_closed")
            self._active_operations += 1
        try:
            return method(self, *args, **kwargs)
        finally:
            with self._condition:
                self._active_operations -= 1
                self._condition.notify_all()
    return call


def serial_inventory():
    """Describe OS devices without opening a serial port or guessing hand sides."""
    result = []
    paths = sorted(list(Path("/sys/class/tty").glob("ttyUSB*")) +
                   list(Path("/sys/class/tty").glob("ttyACM*")))
    for tty in paths:
        device = Path("/dev") / tty.name
        item = {"device": str(device), "readable": os.access(device, os.R_OK),
                "writable": os.access(device, os.W_OK)}
        base = (tty / "device").resolve()
        for parent in (base, *base.parents):
            for key in ("manufacturer", "product", "serial", "idVendor", "idProduct"):
                value = parent / key
                try:
                    if key not in item and value.is_file():
                        item[key] = value.read_text().strip()
                except OSError:
                    pass
            if parent == Path("/sys"):
                break
        item["stable_paths"] = [str(p) for p in Path("/dev/serial/by-id").glob("*")
                                if p.resolve() == device]
        result.append(item)
    return result


@dataclass
class _Hand:
    port: str | None
    hand_id: int
    lock: threading.Lock = field(default_factory=threading.Lock)
    cancel: threading.Event = field(default_factory=threading.Event)
    stopping: bool = False
    protocol: object | None = None
    last_state: dict | None = None
    last_state_at: float = 0.0


class InspireHandController:
    def __init__(self, left_port=None, right_port=None, left_id=1, right_id=1,
                 actuate=False, state_dir=None, force_limit=100, speed_limit=100,
                 protocol_factory=None):
        for name, value, low, high in (("left_id", left_id, 1, 254),
                                       ("right_id", right_id, 1, 254),
                                       ("force_limit", force_limit, 1, 1000),
                                       ("speed_limit", speed_limit, 1, 1000)):
            if type(value) is not int or not low <= value <= high:
                raise ValueError(name + " is out of range")
        if type(actuate) is not bool:
            raise ValueError("actuate must be boolean")
        for port in (left_port, right_port):
            if port is not None and (not isinstance(port, str) or not os.path.isabs(port)):
                raise ValueError("serial ports must be explicit absolute paths")
        if left_port and right_port:
            same = os.path.realpath(left_port) == os.path.realpath(right_port)
            try:
                same = same or os.path.samefile(left_port, right_port)
            except OSError:
                pass
            if same:
                raise ValueError("left and right require different physical serial devices")
        self.hands = {"left": _Hand(left_port, left_id), "right": _Hand(right_port, right_id)}
        self._hardware = {side: {"port": os.path.realpath(h.port) if h.port else None, "id": h.hand_id}
                          for side, h in self.hands.items()}
        self.actuate = actuate
        self.force_limit, self.speed_limit = force_limit, speed_limit
        self._factory = protocol_factory or self._open_protocol
        self._mutex = threading.RLock()
        self._condition = threading.Condition(self._mutex)
        self._active_operations = 0
        self._closed = False
        default_state = Path(os.getenv("XDG_STATE_HOME", str(Path.home() / ".local/state")))
        self.state_dir = Path(state_dir) if state_dir is not None else default_state / "astra-navigation/inspire-hand"
        self.state_dir.mkdir(parents=True, exist_ok=True, mode=0o700)
        self._lease = os.open(str(self.state_dir / "controller.lock"), os.O_RDWR | os.O_CREAT, 0o600)
        try:
            fcntl.flock(self._lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._db = sqlite3.connect(str(self.state_dir / "receipts.sqlite3"),
                                       timeout=3, check_same_thread=False)
            self._db.execute("PRAGMA journal_mode=WAL")
            self._db.execute("PRAGMA synchronous=FULL")
            self._db.execute("CREATE TABLE IF NOT EXISTS requests ("
                             "id TEXT PRIMARY KEY, signature TEXT NOT NULL, receipt TEXT NOT NULL)")
            self._db.execute("CREATE TABLE IF NOT EXISTS metadata (key TEXT PRIMARY KEY, value TEXT NOT NULL)")
            identity = json.dumps(self._hardware, sort_keys=True)
            previous = self._db.execute("SELECT value FROM metadata WHERE key='hardware'").fetchone()
            has_requests = self._db.execute("SELECT 1 FROM requests LIMIT 1").fetchone() is not None
            if has_requests and (previous is None or previous[0] != identity):
                raise ValueError("receipt directory is bound to different hand ports or IDs")
            self._db.execute("INSERT OR REPLACE INTO metadata VALUES ('hardware', ?)", (identity,))
            # A dead predecessor may have sent any part of a move. Never replay it.
            for rid, raw in self._db.execute("SELECT id, receipt FROM requests").fetchall():
                receipt = json.loads(raw)
                if receipt.get("status") == "executing":
                    receipt.update(ok=False, status="outcome_unknown", error="previous_process_interrupted",
                                   outcome_unknown=True, reached=False)
                    self._db.execute("UPDATE requests SET receipt=? WHERE id=?", (json.dumps(receipt), rid))
            self._db.commit()
        except Exception:
            if hasattr(self, "_db"):
                self._db.close()
            os.close(self._lease)
            raise

    @staticmethod
    def _open_protocol(side, port, hand_id):
        transport = SerialTransport(port).open()
        try:
            return InspireHandProtocol(transport, hand_id=hand_id)
        except Exception:
            transport.close()
            raise

    def _protocol(self, side):
        hand = self.hands[side]
        if hand.protocol is None:
            hand.protocol = self._factory(side, hand.port, hand.hand_id)
        return hand.protocol

    def _discard(self, side):
        hand = self.hands[side]
        protocol, hand.protocol = hand.protocol, None
        if protocol is not None:
            try:
                protocol.close()
            except Exception:
                pass

    @staticmethod
    def _validate_state(value, angle_fields):
        for field_name in angle_fields:
            values = value.get(field_name)
            minimum = -1 if field_name == "angle_targets" else 0
            if not isinstance(values, (list, tuple)) or len(values) != 6 or any(
                    type(v) is not int or not minimum <= v <= 1000 for v in values):
                raise ValueError("invalid_" + field_name)
        for field_name in ("errors", "statuses", "temperatures_c"):
            values = value.get(field_name)
            if not isinstance(values, (list, tuple)) or len(values) != 6 or any(
                    type(v) is not int or not 0 <= v <= 255 for v in values):
                raise ValueError("invalid_" + field_name)

    def _read(self, side):
        value = self._protocol(side).read_state()
        self._validate_state(value, ("positions", "angle_targets", "force_limits", "speed_settings"))
        value = dict(value)
        hand = self.hands[side]
        hand.last_state, hand.last_state_at = value, time.monotonic()
        return value

    @staticmethod
    def _healthy(state):
        if any(state["errors"]):
            return "hand_fault"
        if any(s not in (0, 1, 2, 3, 5, 6, 7) for s in state["statuses"]):
            return "hand_status_unknown"
        if any(s in (5, 6, 7) for s in state["statuses"]):
            return "hand_protection_active"
        if max(state["temperatures_c"]) >= MAX_TEMPERATURE_C:
            return "hand_over_temperature"
        return None

    def _signature(self, operation, arguments):
        payload = [operation, arguments, self._hardware, self.force_limit, self.speed_limit]
        return hashlib.sha256(json.dumps(payload, sort_keys=True, allow_nan=False).encode()).hexdigest()

    def _cached(self, request_id, signature=None):
        with self._mutex:
            row = self._db.execute("SELECT signature, receipt FROM requests WHERE id=?", (request_id,)).fetchone()
        if row is None:
            return None
        if signature is not None and row[0] != signature:
            return failure("request_id_conflict", request_id=request_id)
        return json.loads(row[1])

    def _begin(self, request_id, signature, side):
        with self._mutex:
            cached = self._cached(request_id, signature)
            if cached is not None:
                return cached
            receipt = {"ok": True, "accepted": True, "request_id": request_id,
                       "side": side, "status": "executing", "reached": False,
                       "dispatched": False, "outcome_unknown": False}
            self._db.execute("INSERT INTO requests VALUES (?,?,?)", (request_id, signature, json.dumps(receipt)))
            self._db.commit()
        return None

    def _save(self, request_id, result):
        result = {"request_id": request_id, **result}
        with self._mutex:
            self._db.execute("UPDATE requests SET receipt=? WHERE id=?", (json.dumps(result, allow_nan=False), request_id))
            self._db.commit()
        return result

    def _unknown_requests(self, side):
        with self._mutex:
            rows = self._db.execute("SELECT id, receipt FROM requests ORDER BY rowid").fetchall()
        return [rid for rid, raw in rows if (lambda r: r.get("outcome_unknown") and
                r.get("side") in (side, "both"))(json.loads(raw))]

    def _fence(self, side, stop_id):
        with self._mutex:
            for rid in self._unknown_requests(side):
                if rid == stop_id:
                    continue
                value = self._cached(rid)
                # A stop of only one hand cannot resolve a failed two-hand stop.
                if value.get("side") == "both" and side != "both":
                    continue
                value.update(ok=False, status="interrupted", outcome_unknown=False,
                             historical_outcome_unknown=True, superseded_by_stop=stop_id)
                self._db.execute("UPDATE requests SET receipt=? WHERE id=?", (json.dumps(value), rid))
            self._db.commit()

    @staticmethod
    def _valid_request(request_id, reason):
        return isinstance(request_id, str) and REQUEST_ID.fullmatch(request_id) and \
            isinstance(reason, str) and 1 <= len(reason) <= 500

    def _preflight(self, side, write=False):
        if self._closed:
            return failure("controller_closed")
        if not isinstance(side, str) or side not in self.hands:
            return failure("invalid_side")
        if write and not self.actuate:
            return failure("read_only")
        if not self.hands[side].port:
            return failure("hand_port_not_configured", side=side)
        return None

    @_operation
    def state(self, side="both"):
        if side not in ("left", "right", "both"):
            return failure("invalid_side")
        selected = ("left", "right") if side == "both" else (side,)
        result = {"ok": True, "model": "RH56DFQ", "firmware_version": None,
                  "firmware_verified": False, "actuate": self.actuate,
                  "finger_order": FINGER_ORDER, "angle_units": "device_0_to_1000",
                  "hands": {}, "serial_inventory": serial_inventory()}
        for name in selected:
            hand = self.hands[name]
            error = self._preflight(name)
            if error:
                result["hands"][name] = {"available": False, **error}
                result["ok"] = False
                continue
            if not hand.lock.acquire(blocking=False):
                value = {"available": hand.last_state is not None, "busy": True,
                         "cached": True, "age_ms": (time.monotonic()-hand.last_state_at)*1000}
                if hand.last_state is not None:
                    value.update(hand.last_state)
                result["hands"][name] = value
                continue
            try:
                result["hands"][name] = {"available": True, "cached": False, "age_ms": 0,
                                         **self._read(name)}
            except (InspireHandError, OSError, ValueError) as exc:
                result["hands"][name] = {"available": False, **self._exception(exc, False)}
                result["ok"] = False
                self._discard(name)
            finally:
                hand.lock.release()
        return result

    @staticmethod
    def _exception(exc, wrote):
        code = getattr(exc, "code", None) or getattr(exc, "error", None) or type(exc).__name__
        return failure(str(code), detail=str(exc), accepted=bool(wrote), dispatched=bool(wrote),
                       outcome_unknown=bool(wrote))

    def _limits(self, protocol, state, mark_write):
        for field_name, limit, method in (("force_limits", self.force_limit, protocol.write_forces),
                                          ("speed_settings", self.speed_limit, protocol.write_speeds)):
            current = list(state[field_name])
            bounded = [min(v, limit) for v in current]
            if bounded != current:
                mark_write()
                method(bounded)

    def _confirm_stopped(self, side, target, wait_s=.75):
        """An ACK or a transient position match is not physical completion."""
        deadline = time.monotonic() + wait_s
        previous = None
        while True:
            measured = self._read(side)
            healthy = self._healthy(measured) is None
            stationary_status = all(value in (2, 3) for value in measured["statuses"])
            close_to_target = max(abs(a-b) for a, b in zip(target, measured["positions"])) <= ARRIVAL_TOLERANCE
            stable = previous is not None and max(abs(a-b) for a, b in
                                                   zip(previous, measured["positions"])) <= 5
            if healthy and stationary_status and close_to_target and stable:
                return True, measured
            if not healthy or time.monotonic() >= deadline or self._closed:
                return False, measured
            previous = list(measured["positions"])
            time.sleep(.05)

    @_operation
    def move(self, request_id, reason, side, angles, duration_s=2.0):
        if not self._valid_request(request_id, reason):
            return failure("invalid_request")
        if not isinstance(angles, (list, tuple)) or len(angles) != 6 or any(
                type(v) is not int or not 0 <= v <= 1000 for v in angles):
            return failure("invalid_angles")
        if type(duration_s) not in (int, float) or not math.isfinite(duration_s) or not .5 <= duration_s <= 15:
            return failure("invalid_duration")
        error = self._preflight(side, write=True)
        if error:
            return error
        arguments = dict(request_id=request_id, reason=reason, side=side,
                         angles=list(angles), duration_s=float(duration_s))
        signature = self._signature("move", arguments)
        cached = self._cached(request_id, signature)
        if cached is not None:
            return cached
        unknown = self._unknown_requests(side)
        if unknown:
            return failure("unresolved_hand_motion", request_ids=unknown)
        hand = self.hands[side]
        if not hand.lock.acquire(blocking=False):
            return failure("hand_busy", side=side)
        wrote = False
        def mark_write():
            nonlocal wrote
            wrote = True
        try:
            # The stop path sets stopping/cancel under this same lock. A move
            # must never clear a stop that arrived during its journal insert.
            with self._mutex:
                if hand.stopping or self._closed:
                    return failure("hand_stopping", side=side)
                hand.cancel.clear()
                cached = self._begin(request_id, signature, side)
            if cached is not None:
                return cached
            state = self._read(side)
            if hand.cancel.is_set() or self._closed:
                return self._save(request_id, {"ok": False, "accepted": True, "side": side,
                    "status": "interrupted", "reached": False, "dispatched": False, "outcome_unknown": False})
            problem = self._healthy(state)
            start = list(state["positions"])
            if problem:
                return self._save(request_id, failure(problem, side=side, state=state, status="rejected"))
            if max(abs(a-b) for a, b in zip(start, angles)) > MAX_MOVE_DELTA:
                return self._save(request_id, failure("move_delta_exceeded", side=side,
                                                      max_delta=MAX_MOVE_DELTA, status="rejected"))
            protocol = self._protocol(side)
            self._limits(protocol, state, mark_write)
            started = time.monotonic()
            steps = max(1, math.ceil(duration_s / .05))
            for step in range(1, steps+1):
                if hand.cancel.wait(max(0, started + step*duration_s/steps-time.monotonic())) or self._closed:
                    return self._save(request_id, {"ok": False, "accepted": True, "side": side,
                        "status": "interrupted", "reached": False, "dispatched": wrote, "outcome_unknown": False})
                # Do not issue a burst of missed waypoints after a delayed serial exchange.
                alpha = min(1, (time.monotonic()-started)/duration_s)
                target = [round(a+(b-a)*alpha) for a, b in zip(start, angles)]
                mark_write()
                protocol.write_angles(target)
                state = self._read(side)
                problem = self._healthy(state)
                if problem:
                    return self._save(request_id, {**failure(problem), "accepted": True,
                        "side": side, "status": "fault", "reached": False, "dispatched": True, "state": state})
                if alpha >= 1:
                    break
            reached, state = self._confirm_stopped(side, angles)
            result = {"ok": reached, "accepted": True, "side": side,
                      "status": "reached" if reached else "not_reached", "reached": reached,
                      "target": list(angles), "positions": list(state["positions"]),
                      "dispatched": wrote, "outcome_unknown": False}
            if not reached:
                result["error"] = "target_not_reached"
            return self._save(request_id, result)
        except (InspireHandError, OSError, ValueError) as exc:
            self._discard(side)
            error = self._exception(exc, wrote)
            return self._save(request_id, {**error, "side": side, "reached": False,
                "status": "outcome_unknown" if error["outcome_unknown"] else "failed"})
        finally:
            hand.lock.release()

    @_operation
    def stop(self, request_id, reason, side="both"):
        if not self._valid_request(request_id, reason):
            return failure("invalid_request")
        if side not in ("left", "right", "both"):
            return failure("invalid_side")
        if self._closed:
            return failure("controller_closed")
        if not self.actuate:
            return failure("read_only")
        selected = ("left", "right") if side == "both" else (side,)
        arguments = dict(request_id=request_id, reason=reason, side=side)
        signature = self._signature("stop", arguments)
        cached = self._begin(request_id, signature, side)
        if cached is not None:
            return cached
        with self._mutex:
            if any(self.hands[name].stopping for name in selected):
                return self._save(request_id, failure("hand_stopping", side=side, status="rejected"))
            for name in selected:
                self.hands[name].stopping = True
                self.hands[name].cancel.set()
        results = {}
        try:
            for name in selected:
                hand = self.hands[name]
                error = self._preflight(name, write=True)
                if error:
                    results[name] = error
                    continue
                if not hand.lock.acquire(timeout=5):
                    results[name] = failure("hand_stop_timeout", outcome_unknown=True)
                    continue
                wrote = False
                def mark_write():
                    nonlocal wrote
                    wrote = True
                try:
                    # Reconnect only to read and explicitly hold, never to replay an old move.
                    self._discard(name)
                    state = self._read(name)
                    problem = self._healthy(state)
                    if problem:
                        results[name] = failure(problem, software_cancelled=True,
                                                physical_hold_confirmed=False, state=state)
                        continue
                    protocol = self._protocol(name)
                    target = list(state["positions"])
                    self._limits(protocol, state, mark_write)
                    mark_write()
                    protocol.write_angles(target)
                    reached, measured = self._confirm_stopped(name, target)
                    results[name] = {"ok": reached, "accepted": True, "reached": reached,
                                     "positions": measured["positions"], "hold_target": target,
                                     "dispatched": True, "outcome_unknown": False}
                    if reached:
                        self._fence(name, request_id)
                except (InspireHandError, OSError, ValueError) as exc:
                    results[name] = self._exception(exc, wrote)
                    self._discard(name)
                finally:
                    hand.lock.release()
        finally:
            with self._mutex:
                for name in selected:
                    self.hands[name].stopping = False
        ok = all(r.get("ok") for r in results.values())
        if ok and side == "both":
            self._fence("both", request_id)
        unknown = any(r.get("outcome_unknown") for r in results.values())
        result = {"ok": ok, "accepted": True, "side": side,
                  "status": "holding" if ok else "outcome_unknown" if unknown else "failed",
                  "reached": ok, "dispatched": any(r.get("dispatched") for r in results.values()),
                  "outcome_unknown": unknown, "hands": results,
                  "software_cancelled": True, "physical_hold_confirmed": ok,
                  "holding_force_may_remain": True, "hardware_emergency_stop": False}
        return self._save(request_id, result)

    @_operation
    def query(self, request_id):
        if self._closed:
            return failure("controller_closed")
        if not isinstance(request_id, str) or not REQUEST_ID.fullmatch(request_id):
            return failure("invalid_request_id")
        value = self._cached(request_id)
        return value if value is not None else failure("request_not_found", request_id=request_id)

    def close(self):
        with self._condition:
            if self._closed:
                return
            self._closed = True
            for hand in self.hands.values():
                hand.cancel.set()
            self._condition.wait_for(lambda: self._active_operations == 0)
        # No shutdown actuator writes. The device can retain its last target/force.
        for side, hand in self.hands.items():
            with hand.lock:
                self._discard(side)
        with self._mutex:
            self._db.close()
            os.close(self._lease)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
