"""Bounded one-arm planning with checked joint paths and Cartesian timing.

Straight Cartesian lines and the shoulder ready point are the fast paths. A
deterministic multi-start IK and joint-space tree can go around an obstruction
when those fail. Every edge uses the outlet's PathClearance sampling rule;
search nodes retain the complete penetration/escape history. The waist and the
other arm remain fixed throughout. A search failure is not a proof that no
collision-free path exists.
"""
from __future__ import annotations

import math
from numbers import Real

import numpy as np

from .arm_kinematics import (ARM, JOINTS, SIDES, WAIST, PathClearance, matrix_rpy, rotation_at_fraction,
                             rotation_vector, rpy_matrix)

DEFAULT_SPEED_M_S = 0.15
MAX_SPEED_M_S = 0.3
# The planner keeps below the joint speed the outlet refuses.
JOINT_SPEED_SHARE = 0.8
POSITION_TOLERANCE_M = 0.002
ORIENTATION_TOLERANCE_RAD = 0.01
# Scale angular rows to a hand-length moment arm for the mixed-unit least squares solve.
_ANGULAR_WEIGHT_M = 0.15
_ORIENTATION_SAMPLE_RAD = 0.10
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
# Fixed operation budgets, independent of wall-clock scheduling and request speed.
# More branches may be explored without changing edge checks, output timing,
# or the direct/ready fast paths; every search still stops at these bounds.
_IK_SEEDS = 128
_MAX_GOALS = 20
_SEARCH_ITERATIONS = 520
_MAX_NODES = 320
_CLEARANCE_BUDGET = 8400
_TREE_STEP_RAD = 0.4
_OUTPUT_STEP_RAD = 0.15
_PRIMES = (2, 3, 5, 7, 11, 13, 17)
_GAUSS_X, _GAUSS_W = np.polynomial.legendre.leggauss(5)


class ArmPlanError(ValueError):
    """A move the planner refuses; ``code`` and ``facts`` are returned to the model."""

    def __init__(self, code, detail="", **facts):
        super().__init__(code + (": " + detail if detail else ""))
        self.code = code
        self.facts = facts


def _vector(value, name):
    try:
        out = np.array([float(item) for item in value], dtype=float)
    except (TypeError, ValueError, OverflowError):
        raise ArmPlanError("invalid_arm_target", name + " must be three numbers") from None
    if out.shape != (3,) or not np.all(np.isfinite(out)):
        raise ArmPlanError("invalid_arm_target", name + " must be three finite numbers")
    return out


def _round(vector, digits=3):
    return [round(float(value), digits) for value in vector]


def rest_posture(side):
    return _REST_LEFT if side == "left" else _REST_LEFT * _MIRROR


def solve_position(model, q, side, target, target_rotation=None):
    """Solve for the tool point and optional tool-to-body rotation of one arm.

    A position-only request favors a quiet wrist. A pose request uses all seven
    joints with a body-frame angular error and the corresponding spatial Jacobian.
    """
    q = np.array(q, dtype=float)
    index = model.arm_slice(side)
    lower, upper = model.arm_limits(side)
    rest = rest_posture(side)
    pose = target_rotation is not None
    inverse_cost = np.ones(ARM) if pose else 1.0 / _JOINT_COST
    damping = 0.008 if pose else _DAMPING
    regularization = damping ** 2 * np.eye(6 if pose else 3)
    locked = np.zeros(ARM, dtype=bool)
    for _ in range(_ITERATIONS):
        arm = model.arm(q, side)
        error = target - arm["tool"]
        angular = rotation_vector(target_rotation @ arm["rotation"].T) if pose else None
        if (float(np.linalg.norm(error)) <= POSITION_TOLERANCE_M / 2
                and (not pose or np.linalg.norm(angular) <= ORIENTATION_TOLERANCE_RAD / 2)):
            return q, True
        if pose:
            jacobian = model.arm_pose_jacobian(arm)
            jacobian[3:] *= _ANGULAR_WEIGHT_M
            error = np.concatenate((error, angular * _ANGULAR_WEIGHT_M))
        else:
            jacobian = model.arm_jacobian(arm)
        jacobian[:, locked] = 0.0
        weighted = jacobian * inverse_cost
        inverse = np.linalg.inv(weighted @ jacobian.T + regularization)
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
    arm = model.arm(q, side)
    return q, bool(np.linalg.norm(target - arm["tool"]) <= POSITION_TOLERANCE_M and
                   (not pose or np.linalg.norm(rotation_vector(target_rotation @ arm["rotation"].T))
                    <= ORIENTATION_TOLERANCE_RAD))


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


def _moving_clearances(model, q, side):
    """Same capsule/volume test, retaining the moving arm's own body gaps.

    The model's combined minimum can conceal this arm entering a volume in
    which the fixed opposite arm already lies. Keep the same per-arm geometry
    and spacing as the outlet, alongside the complete path's aggregate check.
    """
    return model.clearances(q, side)


def _endpoint_blocking(model, q, side):
    gaps = _moving_clearances(model, q, side)
    return min(gaps, key=gaps.get) if min(gaps.values()) < 0.0 else None


def _copy_clearance(clearance):
    copied = PathClearance(clearance.best)
    copied.escaped = dict(clearance.escaped)
    return copied


class _SearchExhausted(Exception):
    pass


def _tool_acceleration_bound(model, side, delta):
    """Bound |p''(t)| on a joint-linear edge with t in [0, 1]."""
    cumulative = np.cumsum(np.abs(delta))
    bound = np.linalg.norm(model.tool) * cumulative[-1] ** 2
    for j, (offset, _, _) in enumerate(model.chains[side][1:]):
        bound += np.linalg.norm(offset) * cumulative[j] ** 2
    return float(bound)


def _keeps_position(model, side, start, end, anchor, radius):
    """Certify the continuous TCP path stays inside the requested position tolerance."""
    delta = end - start
    acceleration = _tool_acceleration_bound(model, side, delta[model.arm_slice(side)])
    # Linear interpolation of p has an error of at most max|p''| * h² / 8.
    # The norm of a straight chord relative to anchor is largest at an endpoint.
    count = max(1, math.ceil(math.sqrt(acceleration / (8 * POSITION_TOLERANCE_M * .05))))
    remainder = acceleration / (8 * count ** 2)
    for sample in (0, count, *range(1, count)):
        tool = model.tool_position(start + delta * (sample / count), side)
        if np.linalg.norm(tool - anchor) + remainder > radius:
            return False
    return True


class _SearchChecks:
    def __init__(self, model, side, anchor=None, radius=0.0):
        self.model, self.side, self.remaining = model, side, _CLEARANCE_BUDGET
        self.anchor, self.radius = anchor, radius

    def edge(self, start, end, clearance):
        if not self.model.within_limits(end):
            return None
        if self.anchor is not None and not _keeps_position(self.model, self.side, start, end, self.anchor, self.radius):
            return None
        checked = _copy_clearance(clearance)
        for q in interpolate(start, end, float(self.model.data["limits"]["max_check_step_rad"])):
            if self.remaining <= 0:
                raise _SearchExhausted()
            self.remaining -= 1
            if checked.step(_moving_clearances(self.model, q, self.side)) is not None:
                return None
        return checked

    def path(self, start, points):
        clearance = PathClearance(_moving_clearances(self.model, start, self.side))
        previous = start
        for point in points:
            clearance = self.edge(previous, point, clearance)
            if clearance is None:
                return False
            previous = point
        return True


def _halton(number):
    values = []
    for base in _PRIMES:
        n, fraction, value = number, 1.0, 0.0
        while n:
            fraction /= base
            value += fraction * (n % base)
            n //= base
        values.append(value)
    return np.array(values)


def _posture_seeds(model, q_start, side):
    """Repeatable, mirror-symmetric local and wide IK/search initial postures."""
    index = model.arm_slice(side)
    lower, upper = model.arm_limits(side)
    mirror = np.ones(ARM) if side == "left" else _MIRROR
    canonical = q_start[index] * mirror
    seeds = [q_start.copy()]
    postures = [_REST_LEFT,
                [0.2, 0.8, 0.0, 0.6, 0.0, 0.0, 0.0],
                [-0.6, 0.6, 0.0, 0.6, 0.0, 0.0, 0.0],
                [0.6, 0.6, 0.0, 0.3, 0.0, -0.6, 0.0],
                [0.7, 0.4, 0.0, 0.1, 0.0, -0.6, 0.0],
                [-0.5, 1.0, 0.5, 1.2, 0.0, 0.0, 0.0]]
    for posture in postures:
        q = q_start.copy()
        q[index] = np.clip(np.asarray(posture) * mirror, lower, upper)
        seeds.append(q)
    for number in range(1, _IK_SEEDS - len(seeds) + 1):
        q = q_start.copy()
        if number % 3:
            arm = canonical + (2 * _halton(number) - 1) * np.array([1.2, 0.9, 1.7, 1.2, 1.5, 1.2, 1.5])
            q[index] = np.clip(arm * mirror, lower, upper)
        else:
            # Use canonical bounds, so right-arm exploration mirrors left.
            a, b = np.minimum(lower * mirror, upper * mirror), np.maximum(lower * mirror, upper * mirror)
            q[index] = np.clip((a + (b - a) * _halton(number)) * mirror, lower, upper)
        seeds.append(q)
    return seeds


def _joint_detour(model, q_start, side, goal, goal_rotation=None, anchor=None, radius=0.0):
    """Bounded goal-biased tree over this arm, followed by checked shortcuts."""
    if goal_rotation is not None:
        # A fully specified pose fixes the wrist origin, irrespective of IK branch.
        wrist_goal = goal - goal_rotation @ model.tool
        shoulder = model.arm(q_start, side)["shoulder"]
        reach = sum(np.linalg.norm(offset) for offset, _, _ in model.chains[side][1:])
        slack = POSITION_TOLERANCE_M + np.linalg.norm(model.tool) * ORIENTATION_TOLERANCE_RAD
        if np.linalg.norm(wrist_goal - shoulder) > reach + slack:
            return None, False, None
    seeds = _posture_seeds(model, q_start, side)
    index = model.arm_slice(side)
    goals, reached_any, blocking = [], False, None
    for seed in seeds:
        solved, reached = solve_position(model, seed, side, goal, goal_rotation)
        if not reached or not model.within_limits(solved):
            continue
        reached_any = True
        collision = _endpoint_blocking(model, solved, side)
        if collision is not None:
            blocking = collision
        elif all(float(np.max(np.abs(solved[index] - other[index]))) > 0.05 for other in goals):
            goals.append(solved)
            if len(goals) == _MAX_GOALS:
                break
    if not goals:
        return None, reached_any, blocking
    goals.sort(key=lambda q: float(np.linalg.norm(q[index] - q_start[index])))
    checks = _SearchChecks(model, side, anchor, radius)
    initial = PathClearance(_moving_clearances(model, q_start, side))
    nodes = [(q_start, -1, initial)]

    def reconstruct(number, end):
        path = [end]
        while number > 0:
            point, number, _ = nodes[number]
            path.append(point)
        return list(reversed(path))

    def shortcut(path):
        # Replaying from the true start also checks how removing a waypoint
        # changes penetration history; an edge-local reset would be unsafe.
        for _ in range(2):
            changed = False
            for left in range(-1, len(path) - 1):
                for right in range(len(path) - 1, left + 1, -1):
                    candidate = path[:left + 1] + path[right:]
                    if len(candidate) < len(path) and checks.path(q_start, candidate):
                        path, changed = candidate, True
                        break
                if changed:
                    break
            if not changed:
                break
        return path

    try:
        # Alternate IK branches often already admit a safe joint-linear path.
        for target in goals:
            if checks.edge(q_start, target, initial) is not None:
                return [target], True, None
        samples = seeds[1:]
        for iteration in range(_SEARCH_ITERATIONS):
            if len(nodes) >= _MAX_NODES:
                break
            if iteration % 4 == 0:
                wanted = goals[(iteration // 4) % len(goals)]
            elif iteration < len(samples):
                wanted = samples[iteration]
            else:
                wanted = seeds[(iteration * 13) % len(seeds)]
            nearest = min(range(len(nodes)), key=lambda n: float(np.linalg.norm(nodes[n][0][index] - wanted[index])))
            previous, _, history = nodes[nearest]
            delta = wanted[index] - previous[index]
            largest = float(np.max(np.abs(delta)))
            if largest < 1e-6:
                continue
            point = previous.copy()
            point[index] += delta * min(1.0, _TREE_STEP_RAD / largest)
            checked = checks.edge(previous, point, history)
            if checked is None:
                continue
            nodes.append((point, nearest, checked))
            number = len(nodes) - 1
            for target in sorted(goals, key=lambda q: float(np.linalg.norm(q[index] - point[index])))[:3]:
                if checks.edge(point, target, checked) is not None:
                    path = reconstruct(number, target)
                    try:
                        path = shortcut(path)
                    except _SearchExhausted:
                        pass  # The already validated tree path remains usable.
                    return path, True, None
    except _SearchExhausted:
        pass
    return None, True, None


def _resample(points, start, budget):
    if len(points) > budget:
        raise ArmPlanError("arm_path_point_budget", "a checked path needs more waypoints than the outlet accepts")
    counts, previous = [], start
    for point in points:
        counts.append(max(1, int(math.ceil(float(np.max(np.abs(point - previous))) / _OUTPUT_STEP_RAD))))
        previous = point
    while sum(counts) > budget:
        largest = max(range(len(counts)), key=counts.__getitem__)
        counts[largest] -= 1
    result, previous = [], start
    for point, count in zip(points, counts):
        result.extend(previous + (point - previous) * (number / count) for number in range(1, count + 1))
        previous = point
    return result


def _time_path(model, start, points, side, speed):
    """Tool arc length and speed bounds for the actual joint-linear segments."""
    joint_speed = float(model.data["limits"]["max_joint_speed_rad_s"]) * JOINT_SPEED_SHARE
    durations, path_m, previous = [], 0.0, start
    index = model.arm_slice(side)
    for point in points:
        delta = point[index] - previous[index]
        integral = 0.0
        for x, weight in zip(_GAUSS_X, _GAUSS_W):
            q = previous + (point - previous) * ((x + 1) / 2)
            integral += float(weight) * float(np.linalg.norm(model.jacobian(q, side) @ delta)) / 2
        # p'' along a joint-linear segment is bounded by the sum of each link
        # translation's length times its ancestor angular-speed sum squared.
        # Three p' samples plus this Lipschitz remainder bound the entire edge.
        acceleration = _tool_acceleration_bound(model, side, delta)
        sampled_speed = max(float(np.linalg.norm(model.jacobian(previous + (point - previous) * t, side) @ delta))
                            for t in (0.0, 0.5, 1.0))
        duration = max((sampled_speed + acceleration / 4) / speed,
                       float(np.max(np.abs(delta))) / joint_speed,
                       float(model.data["limits"]["min_segment_s"]))
        durations.append(math.ceil(duration * 1e4 - 1e-9) / 1e4)
        path_m += integral
        previous = point
    return durations, path_m


def _line(model, q_from, side, start_tool, goal, speed, clearance, budget, goal_rotation=None):
    """Linear tool translation and optional shortest-arc tool rotation."""
    limits = model.data["limits"]
    distance = float(np.linalg.norm(goal - start_tool))
    samples = distance / float(model.data["sample_spacing_m"])
    if goal_rotation is not None:
        start_rotation = model.arm(q_from, side)["rotation"]
        displacement = rotation_vector(goal_rotation @ start_rotation.T)
        samples = max(samples, float(np.linalg.norm(displacement)) / _ORIENTATION_SAMPLE_RAD)
    count = max(1, min(budget, int(math.ceil(samples - 1e-9))))
    joint_speed = float(limits["max_joint_speed_rad_s"]) * JOINT_SPEED_SHARE
    check_step = float(limits["max_check_step_rad"])
    q, hand = q_from.copy(), start_tool
    points, durations = [], []
    for step in range(1, count + 1):
        fraction = step / count
        wanted = start_tool + (goal - start_tool) * fraction
        rotation = rotation_at_fraction(start_rotation, displacement, fraction) if goal_rotation is not None else None
        solved, reached = solve_position(model, q, side, wanted, rotation)
        if not reached:
            facts = {}
            if goal_rotation is not None:
                facts["target_rpy_rad"] = matrix_rpy(goal_rotation).tolist()
                facts["nearest_rpy_rad"] = matrix_rpy(model.arm(q, side)["rotation"]).tolist()
            raise ArmPlanError("target_unreachable", "the hand cannot reach this target along the line",
                               target=_round(goal), nearest_reachable=_round(hand), **facts)
        for between in interpolate(q, solved, check_step):
            blocking = clearance.step(_moving_clearances(model, between, side))
            if blocking is not None:
                raise ArmPlanError("path_through_body", "the straight line takes the arm into " + blocking,
                                   target=_round(goal), blocking=blocking, nearest_reachable=_round(hand))
        seconds = max(float(np.linalg.norm(wanted - hand)) / speed,
                      float(np.max(np.abs(solved - q))) / joint_speed, float(limits["min_segment_s"]))
        points.append(solved)
        durations.append(seconds)
        q, hand = solved, wanted
    return points, durations


def plan_arm_move(model, q_command, side, target, relative=False, speed_m_s=None, orientation_rpy_rad=None):
    """Joint path that takes one hand's tool point and optional orientation to a goal.

    ``q_command`` is the 17-joint configuration the outlet is commanding now;
    ``target`` is in the body frame, or an offset from the commanded hand
    position when ``relative``. RPY is fixed-axis XYZ radians; a relative rotation
    is applied in the body frame to the commanded orientation. Straight/ready Cartesian paths are preferred;
    bounded joint-space detours are allowed when those are blocked. Returns the
    actual path length and timing, or raises ArmPlanError.
    """
    if side not in SIDES:
        raise ArmPlanError("invalid_arm_side", "side must be left or right")
    q_start = np.array(q_command, dtype=float)
    if q_start.shape != (JOINTS,) or not np.all(np.isfinite(q_start)):
        raise ArmPlanError("arm_state_invalid", "the commanded configuration is not 17 finite angles")
    if not model.within_limits(q_start):
        raise ArmPlanError("arm_state_invalid", "the commanded configuration exceeds the joint limits")
    speed = DEFAULT_SPEED_M_S if speed_m_s is None else float(speed_m_s)
    if not math.isfinite(speed) or speed <= 0:
        raise ArmPlanError("invalid_arm_speed", "speed_m_s must be positive")
    warnings = []
    if speed > MAX_SPEED_M_S:
        speed = MAX_SPEED_M_S
        warnings.append("speed_limited")
    start_arm = model.arm(q_start, side)
    start_tool, start_rotation = start_arm["tool"], start_arm["rotation"]
    goal = _vector(target, "target")
    if relative:
        goal = start_tool + goal
    goal_rotation, angle = None, 0.0
    if orientation_rpy_rad is not None:
        angles = np.asarray(orientation_rpy_rad, dtype=object)
        if angles.shape != (3,) or any(isinstance(v, bool) or not isinstance(v, Real) for v in angles):
            raise ArmPlanError("invalid_arm_target", "orientation_rpy_rad must contain three finite numbers")
        goal_rotation = rpy_matrix(_vector(angles, "orientation_rpy_rad"))
        if relative:
            goal_rotation = goal_rotation @ start_rotation
        displacement = rotation_vector(goal_rotation @ start_rotation.T)
        angle = float(np.linalg.norm(displacement))
    if float(np.linalg.norm(goal)) > MAX_TARGET_M:
        raise ArmPlanError("invalid_arm_target", "target is more than %.0f m from the body" % MAX_TARGET_M)
    distance = float(np.linalg.norm(goal - start_tool))
    if distance < MIN_MOVE_M and angle < ORIENTATION_TOLERANCE_RAD:
        raise ArmPlanError("empty_arm_move", "the commanded hand is already at the requested target",
                           target=_round(goal), hand=_round(start_tool))
    limits = model.data["limits"]
    budget = int(limits["max_points"])
    if budget < 1:
        raise ArmPlanError("arm_path_point_budget", "the outlet accepts no waypoints")
    start_clearance = _moving_clearances(model, q_start, side)
    via = None
    detour_kind = "none"
    anchor = start_tool if goal_rotation is not None and distance <= POSITION_TOLERANCE_M else None
    radius = distance + POSITION_TOLERANCE_M

    def validate_candidate(points):
        if goal_rotation is not None:
            end = model.arm(points[-1], side)
            if (np.linalg.norm(end["tool"] - goal) > POSITION_TOLERANCE_M or
                    np.linalg.norm(rotation_vector(goal_rotation @ end["rotation"].T)) > ORIENTATION_TOLERANCE_RAD):
                raise ArmPlanError("target_unreachable", "the planned endpoint misses the requested pose",
                                   target=_round(goal), target_rpy_rad=matrix_rpy(goal_rotation).tolist(),
                                   nearest_reachable=_round(start_tool))
        blocking = _endpoint_blocking(model, points[-1], side)
        if blocking is not None:
            raise ArmPlanError("path_through_body", "the endpoint collides with " + blocking,
                               target=_round(goal), blocking=blocking,
                               nearest_reachable=_round(start_tool), endpoint_collision=True)
        if anchor is not None:
            previous = q_start
            for point in points:
                if not _keeps_position(model, side, previous, point, anchor, radius):
                    raise ArmPlanError("arm_rotation_position_drift", "the hand would leave the requested position",
                                       nearest_reachable=_round(start_tool), target=_round(goal))
                previous = point

    try:
        points, durations = _line(model, q_start, side, start_tool, goal, speed,
                                  PathClearance(start_clearance), budget, goal_rotation)
        validate_candidate(points)
    except ArmPlanError as direct:
        if direct.code not in ("path_through_body", "target_unreachable", "arm_rotation_position_drift"):
            raise
        points = None
        if direct.code == "path_through_body" and budget >= 2 and anchor is None:
            ready = ready_point(model, q_start, side)
            ready_rotation = None
            if goal_rotation is not None:
                first_length = float(np.linalg.norm(ready - start_tool))
                length = first_length + float(np.linalg.norm(goal - ready))
                ready_rotation = rotation_at_fraction(start_rotation, displacement, first_length / length if length else 0.0)
            clearance = PathClearance(start_clearance)
            try:
                first, _ = _line(model, q_start, side, start_tool, ready, speed, clearance, budget // 2, ready_rotation)
                second, _ = _line(model, first[-1], side, ready, goal, speed, clearance, budget - len(first), goal_rotation)
                validate_candidate(second)
                points, via, detour_kind = first + second, ready, "ready"
            except ArmPlanError:
                pass
        if points is None:
            coarse, reached, blocking = _joint_detour(model, q_start, side, goal, goal_rotation, anchor, radius)
            if coarse is None:
                if reached and blocking is not None:
                    raise ArmPlanError("path_through_body", "no collision-free endpoint was found within the IK budget",
                                       target=_round(goal), blocking=blocking, nearest_reachable=direct.facts["nearest_reachable"],
                                       search_exhausted=True, endpoint_collision=True) from None
                direct.facts["search_exhausted"] = True
                raise direct from None
            points, detour_kind = _resample(coarse, q_start, budget), "joint_space"
            # Report a point on the actual joint-linear detour, not the ready
            # point or an invented Cartesian segment the hand never follows.
            between = []
            previous = q_start
            for point in points:
                between.extend(model.tool_position(q, side) for q in interpolate(previous, point, 0.05))
                previous = point
            axis = goal - start_tool
            def departure(hand):
                if distance < 1e-9:
                    return float(np.linalg.norm(hand - start_tool))
                along = np.clip(float((hand - start_tool) @ axis) / float(axis @ axis), 0.0, 1.0)
                return float(np.linalg.norm(hand - start_tool - along * axis))
            via = max(between, key=departure)
    # Recheck the complete output, including inactive joints, limits, endpoint,
    # and the exact ordered clearance history the outlet uses.
    active = model.arm_slice(side)
    inactive = np.ones(JOINTS, dtype=bool)
    inactive[active] = False
    if len(points) > budget or any(not model.within_limits(q) or not np.array_equal(q[inactive], q_start[inactive])
                                   for q in points):
        raise ArmPlanError("arm_path_invalid", "the path exceeds its joint or waypoint limits")
    validate_candidate(points)
    blocked_index, blocking = check_path(model, q_start, points)
    if blocked_index is not None:
        raise ArmPlanError("path_through_body", "the complete path collides with " + blocking,
                           target=_round(goal), blocking=blocking, nearest_reachable=_round(start_tool))
    checks = _SearchChecks(model, side)
    try:
        valid = checks.path(q_start, points)
    except _SearchExhausted:
        valid = False
    if not valid:
        raise ArmPlanError("path_through_body", "the selected arm cannot leave its initial overlap along this path",
                           target=_round(goal), blocking="body", nearest_reachable=_round(start_tool))
    durations, path_m = _time_path(model, q_start, points, side, speed)
    duration = float(sum(durations))
    if duration > float(limits["max_duration_s"]):
        raise ArmPlanError("arm_move_too_long", "the move would take %.0f s" % duration)
    plan = {"side": side, "target": _round(goal), "start": _round(start_tool), "distance_m": round(distance, 3),
            "path_m": round(path_m, 3), "speed_m_s": round(path_m / duration, 3), "duration_s": round(duration, 3),
            "detour": detour_kind != "none", "detour_kind": detour_kind,
            "q_start": [float(value) for value in q_start],
            "points": [[float(value) for value in point[WAIST:]] for point in points],
            # Rounded up: a segment is never shorter than the speed limits allow.
            "dt": [math.ceil(seconds * 1e4 - 1e-9) / 1e4 for seconds in durations],
            "q_end": [float(value) for value in points[-1]], "warnings": warnings}
    if via is not None:
        plan["via"] = _round(via)
    if goal_rotation is not None:
        plan["target_xyz_m"] = goal.tolist()
        plan["start_rpy_rad"] = matrix_rpy(start_rotation).tolist()
        plan["target_rpy_rad"] = matrix_rpy(goal_rotation).tolist()
    return plan
