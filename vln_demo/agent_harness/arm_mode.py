"""Coordinate navigation clearance, official controller mode and arm ownership."""
from __future__ import annotations

import os
import secrets
import socket
import struct
import threading
import time

_MAGIC, _VERSION = 0x47314E42, 4
_COMMAND = struct.Struct("<IHHIIQffffHHI")
_STATUS = struct.Struct("<IHHQQQIIqqBBHhh")
_STATUS_REQUEST, _RESERVE, _ENTER, _FINISH, _ABORT = 2, 7, 8, 9, 10
_ACCEPTED, _REGULAR_RESERVED, _VELOCITY_INHIBITED = 32, 256, 512
_IDLE, _READY, _FAILED = 0, 3, 5
_REGULAR, _WALK_RUN = (501, 0), (802, 0)
_ERRORS = ("", "arm_mode_unsupported", "arm_mode_switch_disabled", "arm_mode_unsafe",
           "arm_mode_stand_unconfirmed", "arm_mode_sdk_refused", "arm_mode_readback_timeout",
           "arm_mode_aborted", "arm_mode_unexpected")


class ModeOutletClient:
    def __init__(self, path=None):
        self.path = path or os.getenv("G1_NAVIGATION_BRIDGE_SOCKET", "/tmp/g1_navigation_bridge.sock")

    def request(self, kind, owner=0):
        sequence = time.monotonic_ns()
        packet = _COMMAND.pack(_MAGIC, _VERSION, kind, _COMMAND.size, owner >> 32, sequence,
                               0, 0, 0, 0, 0, 0, owner & 0xffffffff)
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
                client.settimeout(0.7)
                client.bind("")
                client.connect(self.path)
                client.send(packet)
                values = _STATUS.unpack(client.recv(_STATUS.size + 1))
        except (OSError, struct.error):
            return None
        magic, version, size, boot, _, reply, flags, _, _, _, sink, state, transition, fsm, mode = values
        if (magic, version, size, reply) != (_MAGIC, _VERSION, _STATUS.size, sequence) or not boot or sink != 2:
            return None
        code = transition >> 8
        return {"boot": boot, "accepted": bool(flags & _ACCEPTED), "phase": transition & 0xff,
                "error": _ERRORS[code] if code < len(_ERRORS) else "arm_mode_unknown_error",
                "mode": (fsm, mode), "controller_state": state,
                "reserved": bool(flags & _REGULAR_RESERVED), "inhibited": bool(flags & _VELOCITY_INHIBITED)}


class ArmModeBridge:
    def __init__(self, arm, lidar, mode=None):
        self.arm = arm
        self.lidar = lidar
        self.mode = mode if mode is not None else ModeOutletClient()
        self.lock = threading.Lock()
        self.pending = None
        self.lease = None
        self.restoring = None

    def request(self, payload):
        op = payload["op"]
        if op == "arm_engage":
            return self.engage(payload)
        if op == "arm_release":
            return self.release(payload)
        if op == "arm_cancel":
            return self.cancel(payload)
        if op == "arm_move":
            with self.lock:
                if self.restoring or not self.lease or self.lease["owner"] != payload.get("owner"):
                    return {"ok": False, "accepted": False, "error": "arm_reservation_owner_mismatch",
                            "dispatched": False}
        return self.arm.request(payload)

    def abort(self, lease):
        self.mode.request(_ABORT, lease["token"])

    def cancel_transitions(self):
        with self.lock:
            for operation in (self.pending, self.restoring):
                if operation:
                    operation[1].set()

    def wait_mode(self, lease, predicate, cancelled, timeout=7.0):
        deadline = time.monotonic() + timeout
        while not cancelled.is_set() and time.monotonic() < deadline:
            state = self.mode.request(_STATUS_REQUEST)
            if state is None or state["boot"] != lease["boot"]:
                return "arm_mode_feedback_lost"
            if state["phase"] == _FAILED:
                return state["error"] or "arm_mode_transition_failed"
            if predicate(state):
                return None
            cancelled.wait(0.04)
        return "arm_mode_aborted" if cancelled.is_set() else "arm_mode_confirmation_timeout"

    def arm_ready(self, cancelled):
        deadline = time.monotonic() + 1.0
        while not cancelled.is_set() and time.monotonic() < deadline:
            arm = self.arm.request({"op": "arm_state"}).get("arm") or {}
            controller = arm.get("controller") or {}
            if controller.get("arm_regular_reserved") and controller.get("arm_sdk_available"):
                return True
            cancelled.wait(0.03)
        return False

    def engage(self, payload):
        owner = payload.get("owner")
        if not isinstance(owner, str) or not owner:
            return {"ok": False, "accepted": False, "error": "arm_owner_invalid"}
        cancelled = threading.Event()
        with self.lock:
            if self.pending or self.lease or self.restoring:
                return {"ok": False, "accepted": False, "error": "arm_mode_busy"}
            self.pending = owner, cancelled
        lease = {"owner": owner, "token": secrets.randbits(64) or 1, "navigation_cleared": False}
        reserved = engaged = False

        def failed(error, **facts):
            return {"ok": False, "accepted": False, "error": error, "mode_transition": {
                "source": source, "target": _REGULAR, "navigation_cleared": lease["navigation_cleared"]}, **facts}

        source = None
        try:
            state = self.arm.request({"op": "arm_state"})
            if (state.get("arm") or {}).get("state") != "released":
                return failed(state.get("error") or "arm_not_released")
            if self.lidar is None:
                return failed("arm_navigation_backend_unavailable")
            if cancelled.is_set():
                return failed("arm_mode_aborted")
            status = self.mode.request(_RESERVE, lease["token"])
            if status is None:
                self.abort(lease)
                return failed("arm_mode_reserve_unconfirmed", outcome_unknown=True)
            source = status["mode"]
            if not status["accepted"]:
                return failed(status["error"] or "arm_mode_reserve_refused")
            reserved = True
            if not status["inhibited"] or source not in (_REGULAR, _WALK_RUN):
                return failed("arm_navigation_inhibit_unconfirmed")
            lease.update(boot=status["boot"], source=source)
            clear = self.lidar.clear_for_arm(cancelled)
            if not clear.get("ok"):
                return failed(clear["error"])
            lease["navigation_cleared"] = True
            if cancelled.is_set():
                return failed("arm_mode_aborted")
            status = self.mode.request(_ENTER, lease["token"])
            if not status or status["boot"] != lease["boot"] or not status["accepted"]:
                return failed((status or {}).get("error") or "arm_mode_enter_unconfirmed")
            error = self.wait_mode(
                lease, lambda s: s["phase"] == _READY and s["mode"] == _REGULAR
                and s["reserved"] and s["inhibited"], cancelled)
            if error:
                return failed(error)
            if not self.arm_ready(cancelled) or cancelled.is_set():
                return failed("arm_mode_aborted" if cancelled.is_set() else "arm_outlet_mode_unconfirmed")
            reply = self.arm.request(payload)
            if not reply.get("accepted"):
                return failed(reply.get("error") or "arm_engage_refused",
                              arm_engage_dispatched=reply.get("dispatched") is not False,
                              arm_engage_outcome_unknown=bool(reply.get("outcome_unknown")))
            with self.lock:
                if cancelled.is_set():
                    return failed("arm_mode_aborted", arm_engage_dispatched=True, arm_engage_outcome_unknown=True)
                self.lease = lease
                engaged = True
            return {**reply, "mode_transition": {"source": source, "target": _REGULAR,
                                                 "navigation_cleared": True, "confirmed": True}}
        finally:
            if reserved and (not engaged or cancelled.is_set()):
                self.abort(lease)
            with self.lock:
                self.pending = None

    def cancel(self, payload):
        owner = payload.get("owner")
        with self.lock:
            pending = self.pending
            if pending and pending[0] == owner:
                pending[1].set()
            else:
                pending = None
            restoring = self.restoring
            if restoring and restoring[0] == owner:
                restoring[1].set()
            else:
                restoring = None
        reply = self.arm.request(payload)
        if pending or restoring:
            return {**reply, "ok": True, "cancelled": True}
        return reply

    def release(self, payload):
        owner = payload.get("owner")
        cancelled = threading.Event()
        with self.lock:
            if self.restoring or self.pending:
                return {"ok": False, "accepted": False, "error": "arm_mode_busy"}
            lease = self.lease
            if lease and lease["owner"] != owner:
                return {"ok": False, "accepted": False, "error": "arm_reservation_owner_mismatch",
                        "dispatched": False}
            self.restoring = owner, cancelled
        release_accepted = False
        try:
            reply = self.arm.request(payload)
            if lease is None or not reply.get("accepted"):
                return reply
            release_accepted = True
            deadline = time.monotonic() + 4.0
            arm = reply.get("arm") or {}
            while arm.get("state") != "released" and time.monotonic() < deadline:
                time.sleep(0.04)
                arm = self.arm.request({"op": "arm_state"}).get("arm") or {}
            released = arm.get("state") == "released"
            reply.update(arm=arm, released=released)
            if (not released or not arm.get("handback_confirmed") or arm.get("fault") or
                    payload.get("force") or cancelled.is_set() or payload.get("reason") == "stopped_during_engage"):
                self.abort(lease)
                return {**reply, "ok": False, "error": "arm_handback_unconfirmed",
                        "mode_restore_confirmed": False}
            status = self.mode.request(_FINISH, lease["token"])
            if status and status["boot"] == lease["boot"] and status["accepted"]:
                error = self.wait_mode(lease, lambda s: s["phase"] == _IDLE and s["mode"] == lease["source"]
                                       and not s["inhibited"], cancelled)
            else:
                error = (status or {}).get("error") or "arm_mode_finish_unconfirmed"
            if error:
                self.abort(lease)
                return {**reply, "ok": False, "error": error, "mode_restore_confirmed": False}
            return {**reply, "ok": True, "mode_restore_confirmed": True, "restored_mode": lease["source"]}
        finally:
            with self.lock:
                self.restoring = None
                if lease and release_accepted:
                    self.lease = None
