"""Independent RH56DFQ controller using Modbus and measured finger positions.

On the tested DFQ, some actuator status registers return FF while idle and
report defined status codes after a command. Keep those values visible and
use positional confirmation for explicit holds and planned clearance steps.
"""
from __future__ import annotations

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


POSITION_TOLERANCE = 10
STATIONARY_TOLERANCE = 5
STATIONARY_SAMPLES = 3
SAMPLE_INTERVAL_S = 0.05


def _distance(left, right):
    return max(abs(a - b) for a, b in zip(left, right))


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
        return state

    @_operation
    def state(self, side="both"):
        result = super().state(side)
        for hand in result.get("hands", {}).values():
            hand["configured_speed_limit"] = self.speed_limit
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

    def _limits(self, protocol, state, mark_write=None):
        # Whole-hand stop also calls this method. It may lower limits, never raise them.
        for field, cap, writer, reader in (
                ("force_limits", self.finger_force or self.force_limit, protocol.write_forces, protocol.read_force_limits),
                ("speed_settings", self.speed_limit, protocol.write_speeds, protocol.read_speed_settings)):
            expected = [min(value, cap) for value in state[field]]
            if list(state[field]) != expected:
                if mark_write is not None:
                    mark_write()
                writer(expected)
            if list(reader()) != expected:
                raise InspireHandError("hand_limit_readback_mismatch")
            state[field] = expected

    def _wait_for_position(self, side, target, wait_s, *, start=None, tolerances=None,
                           expected_register=None, existing_current_protection=(), settled_axis=None,
                           planned_axis=None, superseded=None, next_goal=None,
                           observed_axes=None, cancelled=None):
        """Require matching target and three consecutive stable measurements."""
        deadline = time.monotonic() + wait_s
        hand = self.hands[side]
        stable_from = None
        stable_count = 0
        tolerances = tolerances or [POSITION_TOLERANCE] * 6
        if expected_register is None:
            expected_register = target
        axes = observed_axes if observed_axes is not None else (range(6) if planned_axis is None else (planned_axis,))
        while True:
            state = self._read(side)
            problem = self._healthy(state, existing_current_protection)
            if problem:
                return problem, state
            if start is not None and (hand.cancel.is_set() or self._closed or
                                      (cancelled is not None and cancelled.is_set())):
                return "hand_stopping", state
            if ((superseded is not None and superseded.is_set()) or
                    (next_goal is not None and next_goal.is_set())):
                return "superseded", state
            if any(state["angle_targets"][i] != expected_register[i] for i in axes):
                return "hand_target_readback_mismatch", state
            positions = state["positions"]
            if planned_axis is not None:
                other_fingers_moved = any(abs(positions[i] - start[i]) > POSITION_TOLERANCE
                                          for i in range(6) if i != planned_axis)
                if other_fingers_moved and not finger_step_clear(side, positions, planned_axis, target[planned_axis]):
                    return "index_path_changed", state
            close = all(
                abs(positions[i] - target[i]) <= (
                    max(tolerances[i], ARRIVAL_TOLERANCE)
                    if i == settled_axis and state["statuses"][i] == 2 and state["current_ma"][i] == 0
                    else tolerances[i])
                for i in axes
            )
            close = close and all(state["statuses"][i] != 1 for i in axes)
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

    def _fence(self, side, stop_id):
        # DFQ commands are independent. A hold never resolves historical writes.
        pass

    def _save(self, request_id, result):
        # Keep terminal confirmation across reconnects; never replay an old
        # target just to obtain its completion receipt.
        result = dict(result, request_id=request_id,
                      completed=bool(result.get("reached") or result.get("physical_hold_confirmed")))
        fields = ("ok", "status", "error", "outcome_unknown", "completed", "reached",
                  "side", "finger", "accepted", "dispatched", "angle_acknowledged",
                  "physical_hold_confirmed")
        super()._save(request_id, {key: result[key] for key in fields if key in result})
        return result

    def submission_signature(self, operation, arguments):
        arguments = dict(arguments)
        if operation.startswith("move"):
            arguments["duration_s"] = float(arguments.get("duration_s", 2.0))
        if operation == "stop":
            arguments.setdefault("side", "both")
        else:
            operation = "dfq_" + operation
        return self._signature(operation, arguments)

    @_operation
    def move(self, request_id, reason, side, angles, duration_s=2.0, *, _cancelled=None, _next_goal=None):
        if not isinstance(angles, (list, tuple)) or len(angles) != 6 or any(
                type(v) is not int or not 0 <= v <= 1000 for v in angles):
            return failure("invalid_angles")
        return self._move(request_id, reason, side, list(angles), duration_s,
                          cancelled=_cancelled, next_goal=_next_goal)

    @_operation
    def move_axis(self, request_id, reason, side, finger, angle, duration_s=2.0, *, _cancelled=None, _next_goal=None):
        if finger not in FINGER_ORDER or type(angle) is not int or not 0 <= angle <= 1000:
            return failure("invalid_axis_target")
        return self._move(request_id, reason, side, angle, duration_s, FINGER_ORDER.index(finger),
                          _cancelled, _next_goal)

    def _lower_axis_limits(self, protocol, state, axis, mark_write=None):
        for field, cap, write_axis, read_all in (
                ("speed_settings", self.speed_limit, protocol.write_axis_speed, protocol.read_speed_settings),
                ("force_limits", self.finger_force or self.force_limit,
                 protocol.write_axis_force, protocol.read_force_limits)):
            if state[field][axis] > cap:
                expected = list(state[field])
                expected[axis] = cap
                if mark_write is not None:
                    mark_write()
                write_axis(axis, cap)
                if list(read_all()) != expected:
                    raise InspireHandError("hand_limit_readback_mismatch")
                state[field] = expected

    def _apply_move_force(self, protocol, axis, state):
        # Lower caps before motion. Raise only after the device acknowledged
        # the new angle, so a retained old target never receives extra force.
        if self.finger_force is None:
            return
        expected = list(state["force_limits"])
        if axis is None:
            expected = [self.finger_force] * 6
        else:
            expected[axis] = self.finger_force
        if expected == list(state["force_limits"]):
            return
        if axis is None:
            protocol.write_forces(expected)
        else:
            protocol.write_axis_force(axis, self.finger_force)
        if list(protocol.read_force_limits()) != expected:
            raise InspireHandError("hand_limit_readback_mismatch")

    def _read_move_state(self, side):
        state = self._protocol(side).read_move_state()
        self._validate_state(state, ("positions", "force_limits", "speed_settings"))
        return state

    def _move(self, request_id, reason, side, goal, duration_s, axis=None, cancelled=None, next_goal=None):
        if not self._valid_request(request_id, reason):
            return failure("invalid_request")
        if type(duration_s) not in (int, float) or not math.isfinite(duration_s) or not .5 <= duration_s <= 15:
            return failure("invalid_duration")
        error = self._preflight(side, write=True)
        if error:
            return error
        arguments = dict(request_id=request_id, reason=reason, side=side, duration_s=float(duration_s))
        if axis is None:
            signature = self.submission_signature("move", dict(arguments, angles=goal))
        else:
            signature = self.submission_signature("move_axis", dict(arguments, finger=FINGER_ORDER[axis], angle=goal))
        hand = self.hands[side]
        superseded = threading.Event()
        owns_hand = False
        any_ack = final_ack = writing_angle = False
        step_axis = axis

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
            while (not owns_hand and not superseded.is_set() and not hand.cancel.is_set()
                   and not (cancelled is not None and cancelled.is_set())):
                owns_hand = hand.lock.acquire(timeout=SAMPLE_INTERVAL_S)
            with self._mutex:
                if hand.cancel.is_set() or self._closed or (cancelled is not None and cancelled.is_set()):
                    return self._save(request_id, failure("hand_stopping", side=side, status="interrupted",
                                                          reached=False))
                if superseded.is_set():
                    return self._save(request_id, failure("superseded", side=side, status="superseded",
                                                          reached=False))
            state = self._read_move_state(side)
            start = list(state["positions"])
            protected = tuple(i for i, code in enumerate(state["statuses"])
                              if axis is not None and i != axis and code == 5)
            problem = self._healthy(state, protected)
            if problem:
                return self._save(request_id, failure(problem, side=side, state=state, status="rejected"))
            steps = [(axis, goal)]
            if axis == INDEX:
                steps = plan_index_move(side, start, goal)
                if steps is None:
                    return self._save(request_id, failure(
                        "index_path_blocked", side=side, state=state, status="rejected"))
            protocol = self._protocol(side)
            for index, (step_axis, value) in enumerate(steps):
                final = index == len(steps) - 1
                if axis == INDEX:
                    # Planning may take time. Check the pending sweep against
                    # the current hand geometry, including after thumb detours.
                    state = self._read_move_state(side)
                    problem = self._healthy(state, tuple(i for i in protected if i != step_axis))
                    if not problem and not finger_step_clear(side, state["positions"], step_axis, value):
                        problem = "index_path_changed"
                    if problem:
                        break
                # Serialize cancellation with the full register transaction.
                with self._mutex:
                    if (hand.stopping or hand.cancel.is_set() or self._closed or
                            (cancelled is not None and cancelled.is_set())):
                        problem = "hand_stopping"
                        break
                    if superseded.is_set() or (index > 0 and next_goal is not None and next_goal.is_set()):
                        problem = "superseded"
                        break
                    if step_axis is None:
                        self._limits(protocol, state)
                    else:
                        self._lower_axis_limits(protocol, state, step_axis)
                    writing_angle = True
                    if step_axis is None:
                        protocol.write_angles(value)
                    else:
                        protocol.write_axis_angle(step_axis, value)
                    writing_angle = False
                    any_ack, final_ack = True, final
                    self._apply_move_force(protocol, step_axis, state)

                # Confirm the final target as well as clearance waypoints.
                # A serial ACK only establishes acceptance, not completion.
                pose = list(state["positions"])
                waypoint = list(value) if step_axis is None else pose.copy()
                if step_axis is not None:
                    waypoint[step_axis] = value
                tolerance = [POSITION_TOLERANCE] * 6
                if not final:
                    tolerance[step_axis] = max(1, min(POSITION_TOLERANCE, abs(value - pose[step_axis]) // 2))
                problem, measured = self._wait_for_position(
                    side, waypoint, duration_s, start=pose, tolerances=tolerance,
                    existing_current_protection=protected,
                    settled_axis=THUMB_ROTATION if step_axis in (None, THUMB_ROTATION) else None,
                    planned_axis=step_axis if axis == INDEX else None,
                    observed_axes=None if step_axis is None else (step_axis,),
                    superseded=superseded, next_goal=next_goal, cancelled=cancelled)
                if problem:
                    break

            reached = final_ack and problem is None
            status = "completed"
            if problem == "superseded":
                status = "superseded"
            elif problem == "target_not_reached":
                status = "timeout"
            elif problem:
                status = "interrupted" if any_ack else "rejected"
            result = {"ok": reached, "accepted": any_ack, "side": side, "status": status,
                      "dispatched": any_ack, "angle_acknowledged": final_ack, "reached": reached,
                      "outcome_unknown": False}
            if axis is not None:
                result["finger"] = FINGER_ORDER[step_axis]
            if problem:
                result["error"] = problem
            return self._save(request_id, result)
        except (InspireHandError, OSError, ValueError) as exc:
            self._discard(side)
            # An error exchanging a speed or force register is not a lost ACK
            # for the angle. Preserve known angle acceptance on partial failure.
            # A known write ACK still leaves physical completion uncertain if
            # its subsequent feedback/limit exchange fails.
            unknown = any_ack or (writing_angle and getattr(exc, "outcome_unknown", True))
            dispatched = any_ack or (writing_angle and getattr(exc, "dispatched", True))
            error = failure(getattr(exc, "code", type(exc).__name__), detail=str(exc), side=side,
                            dispatched=dispatched, accepted=dispatched, outcome_unknown=unknown,
                            angle_acknowledged=final_ack, reached=None,
                            status="outcome_unknown" if unknown else "failed")
            if step_axis is not None:
                error["finger"] = FINGER_ORDER[step_axis]
            return self._save(request_id, error)
        finally:
            with self._mutex:
                if self._latest_moves.get(side) is superseded:
                    del self._latest_moves[side]
                if owns_hand:
                    hand.lock.release()

    @_operation
    def stop_axis(self, request_id, reason, side, finger):
        """Hold one idle axis at its measured position."""
        if not self._valid_request(request_id, reason):
            return failure("invalid_request")
        if finger not in FINGER_ORDER:
            return failure("invalid_axis_target")
        error = self._preflight(side, write=True)
        if error:
            return error
        signature = self.submission_signature("stop_axis", dict(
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
            self._lower_axis_limits(self._protocol(side), state, axis, mark_write)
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
            return self._save(request_id, result)
        except (InspireHandError, OSError, ValueError) as exc:
            self._discard(side)
            error = self._exception(exc, wrote)
            return self._save(request_id, {**error, "side": side, "finger": finger,
                                          "physical_hold_confirmed": False,
                                          "status": "outcome_unknown" if wrote else "failed"})
        finally:
            hand.lock.release()
