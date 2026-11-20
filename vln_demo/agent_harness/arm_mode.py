"""Coordinate navigation clearance, official controller mode and arm ownership."""
from __future__ import annotations

import os
import secrets
import socket
import struct
import threading
import time

from .arm_control import ARM_STEP_OPS, valid_arm_step

_MAGIC, _VERSION = 0x47314E42, 4
_COMMAND = struct.Struct("<IHHIIQffffHHI")
_STATUS = struct.Struct("<IHHQQQIIqqBBHhh")
_STATUS_REQUEST, _RESERVE, _ENTER, _FINISH, _ABORT = 2, 7, 8, 9, 10
_STEP_START, _STEP_QUERY, _STEP_CANCEL = 11, 12, 13
_ACCEPTED, _REGULAR_RESERVED, _VELOCITY_INHIBITED = 32, 256, 512
_IDLE, _READY, _FAILED = 0, 3, 5
_REGULAR, _WALK_RUN = (501, 0), (802, 0)
_ERRORS = ("", "arm_mode_unsupported", "arm_mode_switch_disabled", "arm_mode_unsafe",
           "arm_mode_stand_unconfirmed", "arm_mode_sdk_refused", "arm_mode_readback_timeout",
           "arm_mode_aborted", "arm_mode_unexpected")


class ModeOutletClient:
    def __init__(self, path=None):
        self.path = path or os.getenv("G1_NAVIGATION_BRIDGE_SOCKET", "/tmp/g1_navigation_bridge.sock")

    def request(self, kind, owner=0, *, sequence=None, axes=(0, 0, 0, 0)):
        if sequence is None:
            sequence = time.monotonic_ns()
        packet = _COMMAND.pack(_MAGIC, _VERSION, kind, _COMMAND.size, owner >> 32, sequence,
                               *axes, 0, 0, owner & 0xffffffff)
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
        step_status = {1024: "executing", 2048: "finished", 4096: "interrupted"}.get(flags & 7168)
        return {"boot": boot, "accepted": bool(flags & _ACCEPTED), "phase": transition & 0xff,
                "step_status": step_status, "stop_unconfirmed": bool(flags & 8192),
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
        self.moves_in_flight = 0

    def request(self, payload):
        op = payload["op"]
        if op in ARM_STEP_OPS:
            return self.step(payload)
        if op == "arm_state" and payload.get("owner"):
            with self.lock:
                lease = self.lease
            reply = self.arm.request(payload)
            arm = reply.get("arm") or {}
            controller = arm.get("controller") or {}
            trajectory = arm.get("trajectory") or {}
            controlling = (arm.get("engaged") and arm.get("state") in ("holding", "moving") and
                           controller.get("arm_regular_reserved") and controller.get("arm_sdk_available") and
                           controller.get("fsm_id") == 501 and controller.get("fsm_mode") in (0, 1) and
                           (not trajectory.get("active") or trajectory.get("owner") == payload["owner"]))
            with self.lock:
                if arm and reply.get("ok") and lease and self.lease is lease and lease["owner"] == payload["owner"]:
                    reply = {**reply, "arm_lease_id": lease["id"]}
                    # The SDK checks the start packet's age against this host's monotonic clock.
                    if controlling and not self.pending and not self.restoring:
                        reply.update(arm_reservation_id=lease["id"], arm_step_sequence=time.monotonic_ns())
            return reply
        if op == "arm_engage":
            return self.engage(payload)
        if op == "arm_release":
            return self.release(payload)
        if op == "arm_cancel":
            return self.cancel(payload)
        if op == "arm_move":
            with self.lock:
                if self.pending or self.restoring or not self.lease or self.lease["owner"] != payload.get("owner"):
                    return {"ok": False, "accepted": False, "error": "arm_reservation_owner_mismatch",
                            "dispatched": False}
                self.moves_in_flight += 1
            try:
                return self.arm.request(payload)
            finally:
                with self.lock:
                    self.moves_in_flight -= 1
        return self.arm.request(payload)

    def step(self, payload):
        kind = {"arm_step": _STEP_START, "arm_step_query": _STEP_QUERY,
                "arm_step_cancel": _STEP_CANCEL}[payload["op"]]
        sequence = payload.get("id")
        if type(sequence) is not int or not 0 < sequence < (1 << 64):
            return {"ok": False, "accepted": False, "error": "invalid_arm_step_id", "dispatched": False}
        axes = tuple(payload.get(key, 0) for key in ("forward_m", "left_m", "turn_deg")) + (0,)
        if kind == _STEP_START and not valid_arm_step(*axes[:3]):
            return {"ok": False, "accepted": False, "error": "invalid_arm_step", "dispatched": False}
        with self.lock:
            lease = self.lease
            if (not lease or lease["owner"] != payload.get("owner") or
                    lease["id"] != payload.get("reservation_id") or
                    ((self.pending or self.restoring) and kind == _STEP_START)):
                return {"ok": False, "accepted": False, "error": "arm_reservation_owner_mismatch",
                        "dispatched": False}
            if kind == _STEP_START:
                if lease.get("step_id") not in (None, sequence):
                    return {"ok": False, "accepted": False, "error": "arm_step_busy", "dispatched": False}
                if lease.get("step_id") == sequence and lease["step_axes"] != axes:
                    return {"ok": False, "accepted": False, "error": "arm_step_id_conflict", "dispatched": False}
                lease["step_id"] = sequence
                lease["step_axes"] = axes
        return self.step_command(lease, kind, sequence, axes if kind == _STEP_START else (0, 0, 0, 0))

    def step_command(self, lease, kind, sequence, axes=(0, 0, 0, 0)):
        reply = self.mode.request(kind, lease["token"], sequence=sequence, axes=axes)
        if not reply or reply["boot"] != lease["boot"]:
            return {"ok": False, "error": "arm_step_feedback_lost", "outcome_unknown": True}
        status = reply.get("step_status")
        if reply.get("stop_unconfirmed"):
            return {"ok": False, "accepted": True, "status": "interrupted", "error": "arm_step_stop_unconfirmed",
                    "stop_unconfirmed": True, "outcome_unknown": True, "displacement_verified": False}
        if (kind == _STEP_START and not reply["accepted"]) or status in ("finished", "interrupted"):
            with self.lock:
                if lease.get("step_id") == sequence:
                    lease.pop("step_id", None)
        if not reply["accepted"]:
            return {"ok": False, "accepted": False, "error": reply.get("error") or "arm_step_refused",
                    "dispatched": False}
        if status not in ("executing", "finished", "interrupted"):
            return {"ok": False, "error": "arm_step_status_unconfirmed", "outcome_unknown": True}
        return {"ok": status != "interrupted", "accepted": True, "status": status,
                "displacement_verified": False}

    def stop_current_step(self, lease):
        with self.lock:
            sequence = lease.get("step_id") if lease else None
        if sequence is None:
            return None
        return self.step_command(lease, _STEP_CANCEL, sequence)

    def abort(self, lease):
        self.mode.request(_ABORT, lease["token"])

    def cancel_transitions(self):
        with self.lock:
            lease = self.lease
            for operation in (self.pending, self.restoring):
                if operation:
                    operation[1].set()
        self.stop_current_step(lease)

    def release_on_shutdown(self, owner):
        with self.lock:
            if self.lease is None or self.lease["owner"] != owner:
                return
            reservation = self.lease["id"]
        return self.release({"op": "arm_release", "owner": owner, "reservation_id": reservation,
                             "reason": "arm_command_service_shutdown", "force": False})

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

    def previous_lease_problem(self, arm):
        """A software lease can outlive a confirmed handback and operator recovery."""
        if (arm.get("handback_confirmed") is not True or arm.get("engaged") is not False or
                arm.get("weight") != 0 or (arm.get("trajectory") or {}).get("active")):
            return "arm_handback_unconfirmed"
        status = self.mode.request(_STATUS_REQUEST)
        if not status or not status.get("boot"):
            return "arm_mode_feedback_lost"
        if status.get("phase") == _FAILED:
            return status.get("error") or "arm_mode_transition_failed"
        if status.get("phase") != _IDLE or status.get("inhibited") is not False or status.get("reserved") is not False:
            return "arm_mode_busy"
        # Native handback/recovery cannot return to idle with a step still active.
        # A new outlet also enforces command expiry and a standing dwell before entry.
        # A step receipt from the old lease may no longer exist on this boot.
        return None

    def engage(self, payload):
        owner = payload.get("owner")
        if not isinstance(owner, str) or not owner:
            return {"ok": False, "accepted": False, "error": "arm_owner_invalid"}
        cancelled = threading.Event()
        with self.lock:
            if self.pending or self.restoring or self.moves_in_flight:
                return {"ok": False, "accepted": False, "error": "arm_mode_busy"}
            previous = self.lease
            self.pending = owner, cancelled
        lease = {"owner": owner, "token": secrets.randbits(64) or 1, "id": secrets.token_hex(16),
                 "navigation_cleared": False}
        reserved = engaged = False

        def failed(error, **facts):
            return {"ok": False, "accepted": False, "error": error, "mode_transition": {
                "source": source, "target": _REGULAR, "navigation_cleared": lease["navigation_cleared"]}, **facts}

        source = None
        try:
            state = self.arm.request({"op": "arm_state"})
            arm = state.get("arm") or {}
            if state.get("ok") is False or arm.get("state") != "released":
                return failed(state.get("error") or "arm_not_released")
            if previous is not None:
                problem = self.previous_lease_problem(arm)
                if problem:
                    return failed(problem)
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
            with self.lock:
                self.lease = None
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
            return {**reply, "arm_lease_id": lease["id"], "mode_transition": {
                "source": source, "target": _REGULAR, "navigation_cleared": True, "confirmed": True}}
        finally:
            if reserved and (not engaged or cancelled.is_set()):
                self.abort(lease)
            with self.lock:
                self.pending = None

    def cancel(self, payload):
        owner = payload.get("owner")
        with self.lock:
            lease = self.lease if self.lease and self.lease["owner"] == owner else None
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
        step = self.stop_current_step(lease) if not payload.get("id") else None
        reply = self.arm.request(payload)
        if step is not None:
            reply = {**reply, "arm_step_stop": step}
        if pending or restoring:
            return {**reply, "ok": True, "cancelled": True}
        return reply

    def release(self, payload):
        owner = payload.get("owner")
        cancelled = threading.Event()
        with self.lock:
            lease = self.lease
            if ((lease and lease["owner"] != owner) or
                    ("reservation_id" in payload and (not lease or lease["id"] != payload["reservation_id"]))):
                return {"ok": False, "accepted": False, "error": "arm_reservation_owner_mismatch",
                        "dispatched": False}
            if self.restoring or self.pending:
                return {"ok": False, "accepted": False, "error": "arm_mode_busy", "dispatched": False}
            self.restoring = owner, cancelled
        release_accepted = False
        try:
            self.stop_current_step(lease)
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
