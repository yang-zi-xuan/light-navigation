"""Independent RH56DFQ controller using Modbus and measured finger positions.

On the tested DFQ, some actuator status registers return FF while idle and
report defined status codes after a command. Keep those values visible and
confirm motion from consecutive actual positions and the target register.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import threading
import time

from .inspire_dfq_protocol import DFQModbusTransport, InspireDFQProtocol
from .inspire_dfq_index_plan import INDEX, THUMB_ROTATION, finger_step_clear, plan_index_move
from .inspire_hand_control import (
    ARRIVAL_TOLERANCE,
    MAX_TEMPERATURE_C,
    InspireHandController,
    _operation,
    failure,
)
from .inspire_hand_protocol import FINGER_ORDER, InspireHandError


MAX_MOVE_DELTA = 1000
POSITION_TOLERANCE = 10
STATIONARY_TOLERANCE = 5
STATIONARY_SAMPLES = 3
SAMPLE_INTERVAL_S = 0.05


def _distance(left, right):
    return max(abs(a - b) for a, b in zip(left, right))


def _move_status(problem, dispatched, unconfirmed):
    if problem is None:
        return "reached"
    if problem == "target_not_reached":
        return "expired"
    if problem == "superseded":
        return "superseded"
    if unconfirmed:
        return "outcome_unknown"
    return "interrupted" if dispatched else "rejected"


class InspireDFQController(InspireHandController):
    def __init__(self, left_port=None, right_port=None, left_id=1, right_id=1,
                 actuate=False, state_dir=None, force_limit=100, speed_limit=100,
                 protocol_factory=None, finger_force=None):
        if any(type(value) is not int or not 1 <= value <= 247 for value in (left_id, right_id)):
            raise ValueError("DFQ Modbus IDs must be in 1..247")
        if any(type(value) is not int or not 1 <= value <= 100
               for value in (force_limit, speed_limit)):
            raise ValueError("DFQ force and speed limits must be in 1..100")
        if finger_force is not None and (type(finger_force) is not int or not 1 <= finger_force <= 1000):
            raise ValueError("finger_force must be in 1..1000")
        self.finger_force = finger_force
        if state_dir is None:
            state_home = Path(os.getenv("XDG_STATE_HOME", str(Path.home() / ".local/state")))
            state_dir = state_home / "astra-navigation/inspire-dfq"
        self._latest_moves = {}
        super().__init__(left_port=left_port, right_port=right_port, left_id=left_id,
                         right_id=right_id, actuate=actuate, state_dir=state_dir,
                         force_limit=force_limit, speed_limit=speed_limit,
                         protocol_factory=protocol_factory)
        # Old moves could time out a second time while trying to hold. Retain
        # their evidence and IDs without fencing future writes to this hand.
        for side in self.hands:
            for request_id in self._unknown_requests(side):
                receipt = self._cached(request_id)
                if (receipt.get("error") == "target_not_reached" and receipt.get("target")
                        and "physical_hold_confirmed" not in receipt):
                    receipt.update(status="expired", outcome_unknown=False, historical_outcome_unknown=True)
                    self._save(request_id, receipt)

    @staticmethod
    def _open_protocol(side, port, hand_id):
        transport = DFQModbusTransport(port, timeout_s=0.25).open()
        try:
            return InspireDFQProtocol(transport, hand_id)
        except Exception:
            transport.close()
            raise

    def _read(self, side):
        state = super()._read(side)
        current = state.get("current_ma")
        if not isinstance(current, (list, tuple)) or len(current) != 6 or any(
                type(value) is not int or not 0 <= value <= 65535 for value in current):
            self.hands[side].last_state = None
            raise InspireHandError("invalid_hand_current")
        state["status_codes_available"] = not all(value == 255 for value in state["statuses"])
        state["status_unreported_axes"] = [i for i, value in enumerate(state["statuses"]) if value == 255]
        state["axes_in_protection"] = [FINGER_ORDER[i] for i, value in enumerate(state["statuses"])
                                       if value in (5, 6, 7)]
        state["serial_port"] = self.hands[side].port
        if self.finger_force is not None:
            state["configured_finger_force"] = self.finger_force
        state["feedback_mode"] = "position_and_current"
        state["motion_blocker"] = self._healthy(state)
        return state

    @_operation
    def state(self, side="both"):
        result = super().state(side)
        for name, hand in result.get("hands", {}).items():
            hand["configured_speed_limit"] = self.speed_limit
            hand["unresolved_request_ids"] = self._unknown_requests(name)
            if hand["unresolved_request_ids"] and not hand.get("motion_blocker"):
                hand["motion_blocker"] = "unresolved_hand_motion"
        return result

    @staticmethod
    def _healthy(state, existing_current_protection=()):
        if any(state["errors"]):
            return "hand_fault"
        if any(value in (6, 7) or (value == 5 and i not in existing_current_protection)
               for i, value in enumerate(state["statuses"])):
            return "hand_protection_active"
        if max(state["temperatures_c"]) >= MAX_TEMPERATURE_C:
            return "hand_over_temperature"
        if any(value not in (0, 1, 2, 3, 5, 255) for value in state["statuses"]):
            return "hand_status_unknown"
        return None

    def _limits(self, protocol, state, mark_write, *, moving=False):
        # Whole-hand stop also calls this method. It may lower limits, never raise them.
        for field, cap, writer, reader in (
                ("force_limits", self.finger_force or self.force_limit, protocol.write_forces, protocol.read_force_limits),
                ("speed_settings", self.speed_limit, protocol.write_speeds, protocol.read_speed_settings)):
            if moving and self.finger_force is not None and field == "force_limits":
                # The move applies its exact force setting after checking retained targets.
                continue
            expected = [min(value, cap) for value in state[field]]
            if list(state[field]) != expected:
                mark_write()
                writer(expected)
            if list(reader()) != expected:
                raise InspireHandError("hand_limit_readback_mismatch")
            state[field] = expected

    def _wait_for_position(self, side, target, wait_s, *, start=None, tolerances=None,
                           expected_register=None, existing_current_protection=(), settled_axis=None,
                           planned_axis=None, measured_axis=None, superseded=None):
        """Require matching target and three consecutive stable measurements."""
        deadline = time.monotonic() + wait_s
        hand = self.hands[side]
        stable_from = None
        stable_count = 0
        tolerances = tolerances or [POSITION_TOLERANCE] * 6
        if expected_register is None:
            expected_register = target
        axes = range(6) if measured_axis is None else (measured_axis,)
        while True:
            state = self._read(side)
            problem = self._healthy(state, existing_current_protection)
            if problem:
                return problem, state
            if superseded is not None and superseded.is_set():
                return "superseded", state
            if list(state["angle_targets"]) != expected_register:
                return "hand_target_readback_mismatch", state
            positions = state["positions"]
            if planned_axis is not None and any(
                    abs(actual - initial) > POSITION_TOLERANCE
                    for i, (actual, initial) in enumerate(zip(positions, start)) if i != planned_axis):
                return "hand_pose_changed", state
            close = all(
                abs(positions[i] - target[i]) <= (
                    max(tolerances[i], ARRIVAL_TOLERANCE)
                    if i == settled_axis and state["statuses"][i] == 2 and state["current_ma"][i] == 0
                    else tolerances[i])
                for i in axes
            )
            if settled_axis is not None:
                # FF supplies no status. In that case the strict positional
                # tolerance above, zero current and stable samples still apply.
                close = close and state["statuses"][settled_axis] in (2, 255) and state["current_ma"][settled_axis] == 0
            if close:
                if stable_from is None or any(abs(positions[i] - stable_from[i]) > STATIONARY_TOLERANCE for i in axes):
                    stable_from, stable_count = list(positions), 1
                else:
                    stable_count += 1
                if stable_count >= STATIONARY_SAMPLES:
                    return None, state
            else:
                stable_from, stable_count = None, 0
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return "target_not_reached", state
            if self._closed:
                return "controller_closed", state
            # The stop path inherits this routine with start=None and sets cancel itself.
            if start is None:
                time.sleep(min(SAMPLE_INTERVAL_S, remaining))
            elif hand.cancel.wait(min(SAMPLE_INTERVAL_S, remaining)):
                return "hand_stopping", state

    def _confirm_stopped(self, side, target, wait_s=0.75):
        problem, state = self._wait_for_position(side, target, wait_s)
        return problem is None, state

    @_operation
    def move(self, request_id, reason, side, angles, duration_s=2.0):
        if not isinstance(angles, (list, tuple)) or len(angles) != 6 or any(
                type(v) is not int or not 0 <= v <= 1000 for v in angles):
            return failure("invalid_angles")
        return self._move(request_id, reason, side, list(angles), duration_s)

    @_operation
    def move_axis(self, request_id, reason, side, finger, angle, duration_s=2.0):
        if finger not in FINGER_ORDER or type(angle) is not int or not 0 <= angle <= 1000:
            return failure("invalid_axis_target")
        return self._move(request_id, reason, side, angle, duration_s, FINGER_ORDER.index(finger))

    def _lower_axis_limits(self, protocol, state, axis, mark_write, *, moving):
        limits = [("speed_settings", self.speed_limit, protocol.write_axis_speed, protocol.read_speed_settings)]
        if not moving or self.finger_force is None:
            limits.append(("force_limits", self.finger_force or self.force_limit,
                           protocol.write_axis_force, protocol.read_force_limits))
        for field, cap, write_axis, read_all in limits:
            if state[field][axis] > cap:
                expected = list(state[field])
                expected[axis] = cap
                mark_write()
                write_axis(axis, cap)
                if list(read_all()) != expected:
                    raise InspireHandError("hand_limit_readback_mismatch")
                state[field] = expected

    def _reconcile_hold_timeouts(self, side, unknown, request_id):
        """Account for acknowledged hold targets that settled slightly off target.

        Called with the hand locked. A newer acknowledged hold of the same
        axis replaces the older register value. A lost write, failed stop,
        fault, moving axis or different register must remain unresolved.
        """
        receipts = [self._cached(old_id) for old_id in unknown]
        targets = {}
        for old in receipts:
            finger = old.get("finger")
            target = old.get("hold_target")
            if (old.get("side") != side or finger not in FINGER_ORDER or type(target) is not int
                    or old.get("error") != "target_not_reached" or old.get("dispatched") is not True
                    or old.get("physical_hold_confirmed") is not False):
                return False
            targets[FINGER_ORDER.index(finger)] = target
        first = None
        for sample in range(STATIONARY_SAMPLES):
            if sample:
                if self.hands[side].cancel.wait(SAMPLE_INTERVAL_S):
                    return False
            state = self._read(side)
            positions = state["positions"]
            if first is None:
                first = positions
            if self._closed or self._healthy(state) or any(
                    state["angle_targets"][axis] != target or state["statuses"][axis] not in (2, 255)
                    or state["current_ma"][axis] != 0 or abs(positions[axis] - target) > ARRIVAL_TOLERANCE
                    or abs(positions[axis] - first[axis]) > STATIONARY_TOLERANCE
                    for axis, target in targets.items()):
                return False
        for old in receipts:
            old.update(status="expired", outcome_unknown=False, historical_outcome_unknown=True,
                       reconciled_by=request_id)
        with self._mutex, self._db:
            self._db.executemany("UPDATE requests SET receipt=? WHERE id=?",
                                 [(json.dumps(old, allow_nan=False), old["request_id"]) for old in receipts])
        return True

    def _apply_move_force(self, protocol, axis, target, state, mark_write):
        if self.finger_force is None:
            return None
        current = list(state["force_limits"])
        expected = list(current)
        axes = range(6) if axis is None else (axis,)
        for i in axes:
            retained = state["angle_targets"][i]
            if (self.finger_force > current[i] and retained != target[i]
                    and abs(retained - state["positions"][i]) > POSITION_TOLERANCE):
                return "stop_before_force_increase"
            expected[i] = self.finger_force
        if current != expected:
            mark_write(axis)
            if axis is None:
                protocol.write_forces(expected)
            else:
                protocol.write_axis_force(axis, self.finger_force)
            if list(protocol.read_force_limits()) != expected:
                raise InspireHandError("hand_limit_readback_mismatch")
        return None

    def _write_move_target(self, side, axis, target, mark_write, superseded, state):
        # Order the last cancellation check and the write against new submissions.
        with self._mutex:
            hand = self.hands[side]
            if self._closed or hand.stopping or hand.cancel.is_set():
                return "hand_stopping"
            if superseded.is_set():
                return "superseded"
            protocol = self._protocol(side)
            if axis is not None:
                self._lower_axis_limits(protocol, state, axis, lambda: mark_write(axis), moving=True)
            problem = self._apply_move_force(protocol, axis, target, state, mark_write)
            if problem:
                return problem
            mark_write(axis)
            if axis is None:
                protocol.write_angles(target)
            else:
                protocol.write_axis_angle(axis, target[axis])
        return None

    def _run_index_detour(self, side, state, plan, wait_s, protected, mark_write, completed, superseded):
        """The caller owns the hand and the request journal for the whole plan."""
        hand = self.hands[side]
        for axis, goal in plan:
            if superseded.is_set():
                return "superseded", state, None
            if hand.stopping or hand.cancel.is_set() or self._closed:
                return "hand_stopping", state, None
            state = self._read(side)
            if problem := self._healthy(state, tuple(i for i in protected if i != axis)):
                return problem, state, None
            start = list(state["positions"])
            if not finger_step_clear(side, start, axis, goal):
                return "index_path_changed", state, None
            target = start.copy()
            target[axis] = goal
            register = list(state["angle_targets"])
            register[axis] = goal
            problem = self._write_move_target(side, axis, target, mark_write, superseded, state)
            if problem:
                return problem, state, None
            tolerance = [POSITION_TOLERANCE] * 6
            tolerance[axis] = max(1, min(POSITION_TOLERANCE, abs(goal - start[axis]) // 2))
            problem, state = self._wait_for_position(
                side, target, wait_s, start=start, tolerances=tolerance,
                expected_register=register, existing_current_protection=protected,
                settled_axis=axis if axis == THUMB_ROTATION else None, planned_axis=axis,
                superseded=superseded)
            if problem:
                return problem, state, axis
            completed.append({"finger": FINGER_ORDER[axis], "target": goal,
                              "position": state["positions"][axis]})
        return None, state, None

    def _move(self, request_id, reason, side, goal, duration_s, axis=None):
        if not self._valid_request(request_id, reason):
            return failure("invalid_request")
        if type(duration_s) not in (int, float) or not math.isfinite(duration_s) or not .5 <= duration_s <= 15:
            return failure("invalid_duration")
        error = self._preflight(side, write=True)
        if error:
            return error
        arguments = dict(request_id=request_id, reason=reason, side=side, duration_s=float(duration_s))
        if axis is None:
            signature = self._signature("dfq_move", dict(arguments, angles=goal))
        else:
            signature = self._signature("dfq_move_axis", dict(arguments, finger=FINGER_ORDER[axis], angle=goal))
        hand = self.hands[side]
        superseded = threading.Event()
        owns_hand = False
        wrote = False
        last_axis = axis
        plan_detail = {}

        def mark_write(moved_axis=axis):
            nonlocal wrote, last_axis
            wrote = True
            last_axis = moved_axis

        try:
            with self._mutex:
                cached = self._cached(request_id, signature)
                if cached is not None:
                    return cached
                previous = self._latest_moves.get(side)
                if hand.stopping or self._closed or (previous is not None and hand.cancel.is_set()):
                    return failure("hand_stopping", side=side)
                owns_hand = hand.lock.acquire(blocking=False)
                if not owns_hand and previous is None:
                    return failure("hand_busy", side=side)
                self._begin(request_id, signature, side)
                self._latest_moves[side] = superseded
                if previous is None:
                    hand.cancel.clear()
                else:
                    previous.set()

            # Wait only for a preceding move to leave the serial port. A further
            # replacement or an explicit stop also cancels this wait.
            while not owns_hand and not superseded.is_set() and not hand.cancel.is_set():
                owns_hand = hand.lock.acquire(timeout=SAMPLE_INTERVAL_S)
            with self._mutex:
                if hand.cancel.is_set() or self._closed:
                    return self._save(request_id, failure("hand_stopping", side=side, status="interrupted",
                                                          reached=False))
                if superseded.is_set():
                    return self._save(request_id, failure("superseded", side=side, status="superseded",
                                                          reached=False))
            unknown = self._unknown_requests(side)
            if unknown and not self._reconcile_hold_timeouts(side, unknown, request_id):
                return self._save(request_id, failure("unresolved_hand_motion", side=side,
                                                      status="rejected", request_ids=unknown))
            state = self._read(side)
            protected = tuple(i for i, code in enumerate(state["statuses"])
                              if axis is not None and i != axis and code == 5)
            problem = self._healthy(state, protected)
            if problem:
                return self._save(request_id, failure(problem, side=side, state=state, status="rejected"))
            start = list(state["positions"])
            target = list(goal) if axis is None else list(start)
            expected_register = target
            if axis is not None:
                target[axis] = goal
                expected_register = list(state["angle_targets"])
                expected_register[axis] = goal
            if _distance(start, target) > MAX_MOVE_DELTA:
                return self._save(request_id, failure("move_delta_exceeded", side=side,
                                                      max_delta=MAX_MOVE_DELTA, status="rejected"))
            if axis == INDEX:
                state = self._read(side)
                problem = self._healthy(state, protected)
                if problem or _distance(start, state["positions"]) > STATIONARY_TOLERANCE:
                    return self._save(request_id, failure(
                        problem or "hand_not_stationary", side=side, state=state, status="rejected"))
                start = list(state["positions"])
                target = start.copy()
                target[axis] = goal
                expected_register = list(state["angle_targets"])
                expected_register[axis] = goal
                plan = plan_index_move(side, start, goal)
                if plan is None:
                    return self._save(request_id, failure(
                        "index_path_blocked", side=side, state=state, status="rejected"))
                plan_detail = {"planned_steps": [
                    {"finger": FINGER_ORDER[i], "target": value} for i, value in plan]}
                if len(plan) > 1:
                    if any(state["statuses"][i] == 5 for i, _ in plan):
                        return self._save(request_id, failure(
                            "hand_protection_active", side=side, state=state, status="rejected",
                            **plan_detail))
                    completed = plan_detail["completed_steps"] = []
                    problem, state, pending_axis = self._run_index_detour(
                        side, state, plan, duration_s, protected, mark_write, completed, superseded)
                    reached = problem is None
                    status = _move_status(problem, wrote, pending_axis is not None)
                    for moved, value in plan:
                        target[moved] = value
                    result = {"ok": reached, "accepted": True, "side": side,
                              "finger": FINGER_ORDER[INDEX if pending_axis is None else pending_axis],
                              "requested_finger": FINGER_ORDER[INDEX],
                              "status": status,
                              "reached": reached, "target": target, "positions": state["positions"],
                              "dispatched": wrote, "outcome_unknown": status == "outcome_unknown",
                              "current_ma": state["current_ma"], "statuses": state["statuses"],
                              **plan_detail}
                    if problem:
                        result["error"] = problem
                    return self._save(request_id, result)
            # An axis that already reached its existing target need not track
            # closer merely because other axes are being moved.
            measured_targets = target.copy()
            if axis is None:
                for i, goal in enumerate(target):
                    if (goal == state["angle_targets"][i] and state["statuses"][i] == 2
                            and state["current_ma"][i] == 0 and abs(start[i] - goal) <= ARRIVAL_TOLERANCE):
                        measured_targets[i] = start[i]
            if hand.cancel.is_set() or self._closed:
                return self._save(request_id, failure("hand_stopping", side=side, status="rejected"))
            if superseded.is_set():
                return self._save(request_id, failure("superseded", side=side, status="superseded", reached=False))
            protocol = self._protocol(side)
            if axis is None:
                self._limits(protocol, state, mark_write, moving=True)
            problem = self._write_move_target(side, axis, target, mark_write, superseded, state)
            if problem:
                return self._save(request_id, failure(problem, side=side, reached=False, dispatched=wrote,
                                                      status=_move_status(problem, wrote, False)))
            tolerances = [max(1, min(POSITION_TOLERANCE, abs(initial - goal) // 2))
                          if initial != goal else POSITION_TOLERANCE
                          for initial, goal in zip(start, measured_targets)]
            problem, state = self._wait_for_position(
                side, measured_targets, duration_s, start=start, tolerances=tolerances,
                expected_register=expected_register, existing_current_protection=protected,
                settled_axis=axis if axis == THUMB_ROTATION else None,
                planned_axis=axis if axis == INDEX else None,
                measured_axis=None if axis == INDEX else axis, superseded=superseded)
            reached = problem is None
            status = _move_status(problem, True, True)
            result = {"ok": reached, "accepted": True, "side": side,
                      "status": status, "reached": reached, "dispatched": True,
                      "outcome_unknown": status == "outcome_unknown",
                      "start_positions": start, "target": target, "positions": state["positions"],
                      "current_ma": state["current_ma"], "statuses": state["statuses"],
                      "status_codes_available": state["status_codes_available"],
                      "hold_confirmed": False, **plan_detail}
            if axis is not None:
                result["finger"] = FINGER_ORDER[axis]
            if not reached:
                result["error"] = problem
            return self._save(request_id, result)
        except (InspireHandError, OSError, ValueError) as exc:
            self._discard(side)
            error = self._exception(exc, wrote)
            context = {"finger": FINGER_ORDER[last_axis]} if last_axis is not None else {}
            return self._save(request_id, {**error, **context, **plan_detail, "side": side, "reached": False,
                "status": "outcome_unknown" if error["outcome_unknown"] else "failed"})
        finally:
            with self._mutex:
                if self._latest_moves.get(side) is superseded:
                    del self._latest_moves[side]
                if owns_hand:
                    hand.lock.release()

    @_operation
    def stop_axis(self, request_id, reason, side, finger):
        """Hold one idle axis and resolve only receipts for that axis."""
        if not self._valid_request(request_id, reason):
            return failure("invalid_request")
        if finger not in FINGER_ORDER:
            return failure("invalid_axis_target")
        error = self._preflight(side, write=True)
        if error:
            return error
        signature = self._signature("dfq_stop_axis", dict(
            request_id=request_id, reason=reason, side=side, finger=finger))
        cached = self._cached(request_id, signature)
        if cached is not None:
            return cached
        hand = self.hands[side]
        if not hand.lock.acquire(blocking=False):
            return failure("hand_busy", side=side)
        axis = FINGER_ORDER.index(finger)
        wrote = False

        def mark_write():
            nonlocal wrote
            wrote = True

        try:
            with self._mutex:
                if hand.stopping or self._closed:
                    return failure("hand_stopping", side=side)
                if side in self._latest_moves:
                    return failure("hand_busy", side=side)
                cached = self._begin(request_id, signature, side)
            if cached is not None:
                return cached
            state = self._read(side)
            protected = tuple(i for i, code in enumerate(state["statuses"]) if i != axis and code == 5)
            problem = self._healthy(state, protected)
            if problem is None:
                previous = state["positions"]
                state = self._read(side)
                problem = self._healthy(state, protected)
                if problem is None and _distance(previous, state["positions"]) > STATIONARY_TOLERANCE:
                    problem = "hand_not_stationary"
            if self._closed or hand.stopping:
                problem = "hand_stopping"
            if problem:
                return self._save(request_id, failure(
                    problem, side=side, finger=finger, state=state, physical_hold_confirmed=False))
            self._lower_axis_limits(self._protocol(side), state, axis, mark_write, moving=False)
            target = list(state["positions"])
            expected_register = list(state["angle_targets"])
            hold_tolerance = ARRIVAL_TOLERANCE
            if self.finger_force is not None and self.finger_force > state["force_limits"][axis]:
                hold_tolerance = POSITION_TOLERANCE
            reuse_target = (state["statuses"][axis] == 2 and state["current_ma"][axis] == 0
                            and abs(target[axis] - expected_register[axis]) <= hold_tolerance
                            and expected_register[axis] >= 0)
            if reuse_target:
                target[axis] = expected_register[axis]
            else:
                expected_register[axis] = target[axis]
                wrote = True
                self._protocol(side).write_axis_angle(axis, target[axis])
            problem, state = self._wait_for_position(
                side, target, 2.0, expected_register=expected_register,
                existing_current_protection=protected, settled_axis=axis if reuse_target else None)
            held = problem is None
            result = {"ok": held, "accepted": True, "side": side, "finger": finger,
                      "status": "holding" if held else "outcome_unknown" if wrote else "failed",
                      "dispatched": wrote, "outcome_unknown": not held and wrote,
                      "physical_hold_confirmed": held, "hold_target": target[axis],
                      "positions": state["positions"]}
            if problem is not None:
                result["error"] = problem
            saved = self._save(request_id, result)
            if held:
                with self._mutex:
                    for old_id in self._unknown_requests(side):
                        old = self._cached(old_id)
                        if old["side"] == side and old.get("finger") == finger:
                            old.update(ok=False, status="interrupted", outcome_unknown=False,
                                       historical_outcome_unknown=True, superseded_by_stop=request_id)
                            self._save(old_id, old)
            return saved
        except (InspireHandError, OSError, ValueError) as exc:
            self._discard(side)
            error = self._exception(exc, wrote)
            return self._save(request_id, {**error, "side": side, "finger": finger,
                                          "physical_hold_confirmed": False,
                                          "status": "outcome_unknown" if wrote else "failed"})
        finally:
            hand.lock.release()
