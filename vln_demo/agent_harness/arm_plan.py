"""Plan a straight-line hand move: inverse kinematics along the line, then timing.

The model names where a hand should go; this module turns that into a joint-space
path the arm outlet can execute. The hand's tool point moves along a straight
line in the body frame; each small step is solved from the previous solution, so
the arm never jumps between configurations. Only the position of the tool point
is controlled: the four spare degrees of freedom keep the arm near a relaxed
posture and the wrist still.

When the straight line would take the forearm or hand through the robot's own
body, the hand goes first to a ready point in front of its shoulder and from
there in a straight line to the target; the plan names that point as ``via``.
A plan is refused, with the farthest point that can be reached, when the target
is out of reach or inside the body. The outlet repeats the limit, speed and
clearance checks on whatever it receives (arm_outlet_core.hpp); ``check_path``
here is the same test.
"""
from __future__ import annotations

import math

import numpy as np

from .arm_kinematics import ARM, JOINTS, SIDES, WAIST, PathClearance

DEFAULT_SPEED_M_S = 0.15
MAX_SPEED_M_S = 0.3
# The planner keeps below the joint speed the outlet refuses.
JOINT_SPEED_SHARE = 0.8
POSITION_TOLERANCE_M = 0.002
MIN_MOVE_M = 0.005
MAX_TARGET_M = 2.0
_MAX_STEP_RAD = 0.15
_ITERATIONS = 40
_DAMPING = 0.02
_POSTURE_GAIN = 0.03
# Cost of moving each arm joint: the three wrist joints move only when the line needs them.
_JOINT_COST = np.array([1.0, 1.0, 1.0, 1.0, 6.0, 6.0, 6.0])
# Relaxed posture of the left arm (the right mirrors it): elbow bent, a little away from the body.
_REST_LEFT = np.array([0.2, 0.3, 0.0, 0.6, 0.0, 0.0, 0.0])
_MIRROR = np.array([1.0, -1.0, -1.0, 1.0, -1.0, 1.0, -1.0])
# Ready point of the left hand in the torso frame (the right mirrors it): forearm
# forward at waist height, clear of the hip and of the chest.
_READY_LEFT = np.array([0.25, 0.2, 0.06])


class ArmPlanError(ValueError):
    """A move the planner refuses; ``code`` and ``facts`` are returned to the model."""

    def __init__(self, code, detail="", **facts):
        super().__init__(code + (": " + detail if detail else ""))
        self.code = code
        self.facts = facts


def _vector(value, name):
    try:
        out = np.array([float(item) for item in value], dtype=float)
    except (TypeError, ValueError):
        raise ArmPlanError("invalid_arm_target", name + " must be three numbers") from None
    if out.shape != (3,) or not np.all(np.isfinite(out)):
        raise ArmPlanError("invalid_arm_target", name + " must be three finite numbers")
    return out


def _round(vector, digits=3):
    return [round(float(value), digits) for value in vector]


def rest_posture(side):
    return _REST_LEFT if side == "left" else _REST_LEFT * _MIRROR


def solve_position(model, q, side, target):
    """Move the tool point of one arm to ``target``; returns (configuration, reached).

    Damped least squares on the arm's seven joints, weighted so the wrist stays
    still, with a posture term in the null space. A joint that reaches its limit
    stays there for the rest of the solve.
    """
    q = np.array(q, dtype=float)
    index = model.arm_slice(side)
    lower, upper = model.arm_limits(side)
    rest = rest_posture(side)
    inverse_cost = 1.0 / _JOINT_COST
    locked = np.zeros(ARM, dtype=bool)
    for _ in range(_ITERATIONS):
        arm = model.arm(q, side)
        error = target - arm["tool"]
        if float(np.linalg.norm(error)) <= POSITION_TOLERANCE_M / 2:
            return q, True
        jacobian = model.arm_jacobian(arm)
        jacobian[:, locked] = 0.0
        weighted = jacobian * inverse_cost
        inverse = np.linalg.inv(weighted @ jacobian.T + _DAMPING ** 2 * np.eye(3))
        pseudo = weighted.T @ inverse
        step = pseudo @ error
        step += (np.eye(ARM) - pseudo @ jacobian) @ (_POSTURE_GAIN * (rest - q[index]))
        step[locked] = 0.0
        largest = float(np.max(np.abs(step)))
        if largest > _MAX_STEP_RAD:
            step *= _MAX_STEP_RAD / largest
        moved = q[index] + step
        locked |= (moved < lower) | (moved > upper)
        q[index] = np.clip(moved, lower, upper)
    return q, float(np.linalg.norm(target - model.tool_position(q, side))) <= POSITION_TOLERANCE_M


def interpolate(a, b, max_step_rad):
    """Configurations strictly after ``a`` up to and including ``b``, joint-linear."""
    count = max(1, int(math.ceil(float(np.max(np.abs(b - a))) / max_step_rad - 1e-9)))
    return [a + (b - a) * (step / count) for step in range(1, count + 1)]


def check_path(model, start, points):
    """Index and name of the first waypoint whose approach enters the body, or (None, None).

    ``start`` and ``points`` are full 17-joint configurations. The same walk, in
    the same order and with the same step, runs in the arm outlet.
    """
    step = float(model.data["limits"]["max_check_step_rad"])
    clearance = PathClearance(model.clearances(start))
    previous = np.asarray(start, dtype=float)
    for number, point in enumerate(points):
        for q in interpolate(previous, np.asarray(point, dtype=float), step):
            blocking = clearance.step(model.clearances(q))
            if blocking is not None:
                return number, blocking
        previous = np.asarray(point, dtype=float)
    return None, None


def ready_point(model, q, side):
    """Where the hand waits in front of its shoulder, in the body frame."""
    rotation, origin = model.torso(q)
    return origin + rotation @ (_READY_LEFT if side == "left" else _READY_LEFT * np.array([1.0, -1.0, 1.0]))


def _line(model, q_from, side, start_tool, goal, speed, clearance, budget):
    """Joint waypoints taking the tool point straight from ``start_tool`` to ``goal``."""
    limits = model.data["limits"]
    distance = float(np.linalg.norm(goal - start_tool))
    count = max(1, min(budget, int(math.ceil(distance / float(model.data["sample_spacing_m"]) - 1e-9))))
    joint_speed = float(limits["max_joint_speed_rad_s"]) * JOINT_SPEED_SHARE
    check_step = float(limits["max_check_step_rad"])
    q, hand = q_from.copy(), start_tool
    points, durations = [], []
    for step in range(1, count + 1):
        wanted = start_tool + (goal - start_tool) * (step / count)
        solved, reached = solve_position(model, q, side, wanted)
        if not reached:
            raise ArmPlanError("target_unreachable", "the hand cannot reach this far along the line",
                               target=_round(goal), nearest_reachable=_round(hand))
        for between in interpolate(q, solved, check_step):
            blocking = clearance.step(model.clearances(between))
            if blocking is not None:
                raise ArmPlanError("path_through_body", "the straight line takes the arm into " + blocking,
                                   target=_round(goal), blocking=blocking, nearest_reachable=_round(hand))
        seconds = max(float(np.linalg.norm(wanted - hand)) / speed,
                      float(np.max(np.abs(solved - q))) / joint_speed, float(limits["min_segment_s"]))
        points.append(solved)
        durations.append(seconds)
        q, hand = solved, wanted
    return points, durations


def plan_arm_move(model, q_command, side, target, relative=False, speed_m_s=None):
    """Joint path that takes one hand's tool point to ``target``.

    ``q_command`` is the 17-joint configuration the outlet is commanding now;
    ``target`` is in the body frame, or an offset from the commanded hand
    position when ``relative``. The hand moves in a straight line, or through
    the ready point when the line is blocked by the body. Returns the plan;
    raises ArmPlanError.
    """
    if side not in SIDES:
        raise ArmPlanError("invalid_arm_side", "side must be left or right")
    q_start = np.array(q_command, dtype=float)
    if q_start.shape != (JOINTS,) or not np.all(np.isfinite(q_start)):
        raise ArmPlanError("arm_state_invalid", "the commanded configuration is not 17 finite angles")
    speed = DEFAULT_SPEED_M_S if speed_m_s is None else float(speed_m_s)
    if not math.isfinite(speed) or speed <= 0:
        raise ArmPlanError("invalid_arm_speed", "speed_m_s must be positive")
    warnings = []
    if speed > MAX_SPEED_M_S:
        speed = MAX_SPEED_M_S
        warnings.append("speed_limited")
    start_tool = model.tool_position(q_start, side)
    goal = _vector(target, "target")
    if relative:
        goal = start_tool + goal
    if float(np.linalg.norm(goal)) > MAX_TARGET_M:
        raise ArmPlanError("invalid_arm_target", "target is more than %.0f m from the body" % MAX_TARGET_M)
    distance = float(np.linalg.norm(goal - start_tool))
    if distance < MIN_MOVE_M:
        raise ArmPlanError("empty_arm_move", "the hand is already within 5 mm of the target",
                           target=_round(goal), hand=_round(start_tool))
    limits = model.data["limits"]
    budget = int(limits["max_points"]) - 4
    start_clearance = model.clearances(q_start)
    via = None
    try:
        points, durations = _line(model, q_start, side, start_tool, goal, speed,
                                  PathClearance(start_clearance), budget)
    except ArmPlanError as direct:
        if direct.code != "path_through_body":
            raise
        # The body is in the way of the straight line: go round through the ready point.
        ready = ready_point(model, q_start, side)
        clearance = PathClearance(start_clearance)
        try:
            points, durations = _line(model, q_start, side, start_tool, ready, speed, clearance, budget // 2)
        except ArmPlanError:
            raise direct from None
        try:
            second, second_durations = _line(model, points[-1], side, ready, goal, speed, clearance, budget // 2)
        except ArmPlanError as detour:
            # Report whichever attempt got the hand closer to the target.
            def remaining(error):
                return float(np.linalg.norm(goal - np.array(error.facts["nearest_reachable"])))
            raise (detour if remaining(detour) < remaining(direct) else direct) from None
        points, durations, via = points + second, durations + second_durations, ready
    duration = float(sum(durations))
    if duration > float(limits["max_duration_s"]):
        raise ArmPlanError("arm_move_too_long", "the move would take %.0f s" % duration)
    path_m = distance if via is None else float(np.linalg.norm(via - start_tool) + np.linalg.norm(goal - via))
    plan = {"side": side, "target": _round(goal), "start": _round(start_tool), "distance_m": round(distance, 3),
            "path_m": round(path_m, 3), "speed_m_s": round(path_m / duration, 3), "duration_s": round(duration, 3),
            "q_start": [float(value) for value in q_start],
            "points": [[float(value) for value in point[WAIST:]] for point in points],
            # Rounded up: a segment is never shorter than the speed limits allow.
            "dt": [math.ceil(seconds * 1e4 - 1e-9) / 1e4 for seconds in durations],
            "q_end": [float(value) for value in points[-1]], "warnings": warnings}
    if via is not None:
        plan["via"] = _round(via)
    return plan
