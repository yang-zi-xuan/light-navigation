"""Independent RH56DFQ controller using Modbus and measured finger positions.

On the tested DFQ, some actuator status registers return FF while idle and
report defined status codes after a command. Keep those values visible and
confirm motion from consecutive actual positions and the target register.
"""
from __future__ import annotations

import math
import os
from pathlib import Path
import time

from .inspire_dfq_protocol import DFQModbusTransport, InspireDFQProtocol
from .inspire_hand_control import (
    ARRIVAL_TOLERANCE,
    MAX_TEMPERATURE_C,
    InspireHandController,
    _operation,
    failure,
)
from .inspire_hand_protocol import FINGER_ORDER, InspireHandError


MAX_MOVE_DELTA = 800
MAX_CURRENT_MA = 500
POSITION_TOLERANCE = 10
STATIONARY_TOLERANCE = 5
STATIONARY_SAMPLES = 3
SAMPLE_INTERVAL_S = 0.05


def _distance(left, right):
    return max(abs(a - b) for a, b in zip(left, right))


class InspireDFQController(InspireHandController):
    def __init__(self, left_port=None, right_port=None, left_id=1, right_id=1,
                 actuate=False, state_dir=None, force_limit=100, speed_limit=100,
                 protocol_factory=None):
        if any(type(value) is not int or not 1 <= value <= 247 for value in (left_id, right_id)):
            raise ValueError("DFQ Modbus IDs must be in 1..247")
        if any(type(value) is not int or not 1 <= value <= 100
               for value in (force_limit, speed_limit)):
            raise ValueError("DFQ force and speed limits must be in 1..100")
        if state_dir is None:
            state_home = Path(os.getenv("XDG_STATE_HOME", str(Path.home() / ".local/state")))
            state_dir = state_home / "astra-navigation/inspire-dfq"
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
        state["feedback_mode"] = "position_and_current"
        state["motion_blocker"] = self._healthy(state)
        return state

    @staticmethod
    def _healthy(state, existing_current_protection=()):
        if any(state["errors"]):
            return "hand_fault"
        if any(value in (6, 7) or (value == 5 and i not in existing_current_protection)
               for i, value in enumerate(state["statuses"])):
            return "hand_protection_active"
        if max(state["temperatures_c"]) >= MAX_TEMPERATURE_C:
            return "hand_over_temperature"
        if max(state["current_ma"]) >= MAX_CURRENT_MA:
            return "hand_over_current"
        if any(value not in (0, 1, 2, 3, 5, 255) for value in state["statuses"]):
            return "hand_status_unknown"
        return None

    def _limits(self, protocol, state, mark_write):
        super()._limits(protocol, state, mark_write)
        for field, limit, reader in (("force_limits", self.force_limit, protocol.read_force_limits),
                                     ("speed_settings", self.speed_limit, protocol.read_speed_settings)):
            if list(reader()) != [min(value, limit) for value in state[field]]:
                raise InspireHandError("hand_limit_readback_mismatch")

    def _wait_for_position(self, side, target, wait_s, *, start=None, tolerances=None,
                           expected_register=None, existing_current_protection=(), settled_axis=None):
        """Require matching target and three consecutive stable measurements."""
        deadline = time.monotonic() + wait_s
        hand = self.hands[side]
        stable_from = None
        stable_count = 0
        tolerances = tolerances or [POSITION_TOLERANCE] * 6
        if expected_register is None:
            expected_register = target
        while True:
            state = self._read(side)
            problem = self._healthy(state, existing_current_protection)
            if problem:
                return problem, state
            if list(state["angle_targets"]) != expected_register:
                return "hand_target_readback_mismatch", state
            positions = state["positions"]
            if start is not None and any(
                    actual < min(initial, goal) - POSITION_TOLERANCE
                    or actual > max(initial, goal) + POSITION_TOLERANCE
                    for actual, initial, goal in zip(positions, start, target)):
                return "hand_position_outside_move", state
            close = all(
                abs(actual - goal) <= (
                    max(tolerance, ARRIVAL_TOLERANCE)
                    if i == settled_axis and state["statuses"][i] == 2 and state["current_ma"][i] == 0
                    else tolerance)
                for i, (actual, goal, tolerance) in enumerate(zip(positions, target, tolerances))
            )
            if settled_axis is not None:
                close = close and state["statuses"][settled_axis] == 2 and state["current_ma"][settled_axis] == 0
            if close:
                if stable_from is None or _distance(positions, stable_from) > STATIONARY_TOLERANCE:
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
        cached = self._cached(request_id, signature)
        if cached is not None:
            return cached
        hand = self.hands[side]
        if not hand.lock.acquire(blocking=False):
            return failure("hand_busy", side=side)
        wrote = False

        def mark_write():
            nonlocal wrote
            wrote = True

        try:
            with self._mutex:
                if hand.stopping or self._closed:
                    return failure("hand_stopping", side=side)
                unknown = self._unknown_requests(side)
                if unknown:
                    return failure("unresolved_hand_motion", request_ids=unknown)
                hand.cancel.clear()
                cached = self._begin(request_id, signature, side)
            if cached is not None:
                return cached
            state = self._read(side)
            protected = tuple(i for i, code in enumerate(state["statuses"])
                              if axis is not None and i != axis and code == 5)
            problem = self._healthy(state, protected)
            if problem is None:
                first = state["positions"]
                state = self._read(side)
                problem = self._healthy(state, protected)
                if problem is None and _distance(first, state["positions"]) > STATIONARY_TOLERANCE:
                    problem = "hand_not_stationary"
            if problem:
                return self._save(request_id, failure(problem, side=side, state=state, status="rejected"))
            start = list(state["positions"])
            target = list(goal) if axis is None else list(start)
            expected_register = target
            if axis is not None:
                target[axis] = goal
                expected_register = list(state["angle_targets"])
                expected_register[axis] = goal
                if state["force_limits"][axis] > self.force_limit or state["speed_settings"][axis] > self.speed_limit:
                    return self._save(request_id, failure("hand_axis_limits_not_set", side=side, state=state,
                                                          status="rejected"))
            if _distance(start, target) > MAX_MOVE_DELTA:
                return self._save(request_id, failure("move_delta_exceeded", side=side,
                                                      max_delta=MAX_MOVE_DELTA, status="rejected"))
            if hand.cancel.is_set() or self._closed:
                return self._save(request_id, failure("hand_stopping", side=side, status="rejected"))
            protocol = self._protocol(side)
            if axis is None:
                self._limits(protocol, state, mark_write)
            if hand.cancel.is_set() or self._closed:
                return self._save(request_id, failure("hand_stopping", side=side,
                                                      dispatched=wrote, status="interrupted"))
            mark_write()
            if axis is None:
                protocol.write_angles(target)
            else:
                protocol.write_axis_angle(axis, goal)
            tolerances = [max(1, min(POSITION_TOLERANCE, abs(initial - goal) // 2))
                          if initial != goal else POSITION_TOLERANCE
                          for initial, goal in zip(start, target)]
            problem, state = self._wait_for_position(
                side, target, duration_s, start=start, tolerances=tolerances,
                expected_register=expected_register, existing_current_protection=protected,
                settled_axis=axis if axis == FINGER_ORDER.index("thumb_rotation") else None)
            held = False
            if (problem in ("target_not_reached", "hand_position_outside_move")
                    and self._healthy(state, protected) is None and not hand.cancel.is_set() and not self._closed):
                hold_target = list(state["positions"])
                if axis is None:
                    protocol.write_angles(hold_target)
                    held, state = self._confirm_stopped(side, hold_target)
                else:
                    expected_hold = list(state["angle_targets"])
                    expected_hold[axis] = hold_target[axis]
                    protocol.write_axis_angle(axis, hold_target[axis])
                    hold_problem, state = self._wait_for_position(
                        side, hold_target, .75, expected_register=expected_hold,
                        existing_current_protection=protected)
                    held = hold_problem is None
            reached = problem is None
            result = {"ok": reached, "accepted": True, "side": side,
                      "status": "reached" if reached else "holding" if held else "outcome_unknown",
                      "reached": reached, "dispatched": True, "outcome_unknown": not reached and not held,
                      "start_positions": start, "target": target, "positions": state["positions"],
                      "current_ma": state["current_ma"], "statuses": state["statuses"],
                      "status_codes_available": state["status_codes_available"],
                      "hold_confirmed": held}
            if axis is not None:
                result["finger"] = FINGER_ORDER[axis]
            if not reached:
                result["error"] = problem
            return self._save(request_id, result)
        except (InspireHandError, OSError, ValueError) as exc:
            self._discard(side)
            error = self._exception(exc, wrote)
            context = {"finger": FINGER_ORDER[axis]} if axis is not None else {}
            return self._save(request_id, {**error, **context, "side": side, "reached": False,
                "status": "outcome_unknown" if error["outcome_unknown"] else "failed"})
        finally:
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
        try:
            with self._mutex:
                if hand.stopping or self._closed:
                    return failure("hand_stopping", side=side)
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
            if problem is None and (
                    state["force_limits"][axis] > self.force_limit or
                    state["speed_settings"][axis] > self.speed_limit):
                problem = "hand_axis_limits_not_set"
            if self._closed or hand.stopping:
                problem = "hand_stopping"
            if problem:
                return self._save(request_id, failure(
                    problem, side=side, finger=finger, state=state, physical_hold_confirmed=False))
            target = list(state["positions"])
            expected_register = list(state["angle_targets"])
            reuse_target = (state["statuses"][axis] == 2 and state["current_ma"][axis] == 0
                            and abs(target[axis] - expected_register[axis]) <= ARRIVAL_TOLERANCE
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
