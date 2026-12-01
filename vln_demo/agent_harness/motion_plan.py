"""Turn body-frame amounts into timed joystick segments for robot_move.

The model states how far to go and how far to turn; this module chooses the
speeds, the matching joystick values and the hold times. One calibration table
per locomotion controller serves the planner, the archive's predicted path and
the receipt, so the three cannot drift apart.

Body frame: +forward, +left, turns positive to the left (counter-clockwise),
the same convention as map coordinates and ``yaw_deg``.
"""
from __future__ import annotations

import math


# Locomotion controller mapping for the d435_unitree policy on G1 #15
# (hiking_deploy_g1/instinct_onboard/configs/g1_four_policies.yaml): the stick
# minus a 0.15 deadband, rescaled to the axis maximum, then acceleration limited.
# Startup lags were fitted on 2026-11-08 from 31 on-robot turns and the flat
# translations of the same run: a command held for T seconds moves about
# speed x (T - lag). Within one sequence an axis that keeps moving pays no lag.
CALIBRATION = {
    "policy": "d435_unitree",
    "measured": "2026-11-08",
    "deadband": 0.15,
    "max": {"forward_m_s": 1.0, "backward_m_s": 0.6, "lateral_m_s": 0.5, "turn_deg_s": math.degrees(1.57)},
    # Below these the policy answers weakly or not at all (rx 0.3-0.35 barely turned).
    "min_reliable": {"linear_m_s": 0.2, "lateral_m_s": 0.15, "turn_deg_s": 30.0},
    # Unspecified speeds run at each axis's limit; the model asks for less when
    # it wants a short move or a small turn to land more precisely.
    "default": {"forward_m_s": 1.0, "backward_m_s": 0.6, "lateral_m_s": 0.5,
                "turn_deg_s": math.degrees(1.57)},
    "startup_lag_s": {"forward": 0.2, "lateral": 0.3, "turn": 0.22},
}
# Unitree's official controller behind the outlet's velocity output: the stick is
# linear in velocity (no deadband) and its full scale is the encoder section of
# navigation_bridge_official.yaml. Nothing here has been measured on the robot
# yet: the startup lag is taken as zero, so an open-loop move comes out short
# rather than long until it is calibrated.
OFFICIAL_CALIBRATION = {
    "policy": "unitree_official",
    "measured": None,
    "deadband": 0.0,
    "max": {"forward_m_s": 0.6, "backward_m_s": 0.4, "lateral_m_s": 0.3, "turn_deg_s": math.degrees(0.8)},
    "min_reliable": {"linear_m_s": 0.1, "lateral_m_s": 0.1, "turn_deg_s": 10.0},
    "default": {"forward_m_s": 0.6, "backward_m_s": 0.4, "lateral_m_s": 0.3,
                "turn_deg_s": math.degrees(0.8)},
    "startup_lag_s": {"forward": 0.0, "lateral": 0.0, "turn": 0.0},
}
# Read by the tool schema. These bounds are a provisional command envelope,
# not a measured SONIC walking calibration.
SONIC_LIMITS = {
    "policy": "sonic",
    "measured": None,
    "max": {"forward_m_s": 0.4, "backward_m_s": 0.4, "lateral_m_s": 0.4,
            "turn_deg_s": math.degrees(0.8)},
}
CALIBRATIONS = {"custom": CALIBRATION, "official": OFFICIAL_CALIBRATION, "sonic": SONIC_LIMITS}
UNMEASURED_WARNING = "open_loop_amounts_not_calibrated_for_this_controller"
MAX_SEGMENTS = 3
MAX_TOTAL_S = 3600.0
_EPS_M, _EPS_DEG = 0.005, 0.2


class MovePlanError(ValueError):
    """A request the planner refuses; ``code`` is returned to the model."""

    def __init__(self, code, detail=""):
        super().__init__(code + (": " + detail if detail else ""))
        self.code = code


def _number(value, name):
    if value is None:
        return 0.0
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise MovePlanError("invalid_move_amount", name + " must be a finite number")
    return float(value)


def calibration(controller="custom"):
    """The table of one controller; an unknown name is a programming error."""
    return CALIBRATIONS[controller]


def _stick(speed, maximum, deadband):
    """Joystick value whose post-deadband command equals ``speed``."""
    if abs(speed) < 1e-9:
        return 0.0
    value = deadband + (1 - deadband) * min(abs(speed) / maximum, 1.0)
    return math.copysign(round(min(value, 1.0), 4), speed)


def _starts(previous, current):
    """An axis pays the startup lag when it begins, reverses or speeds up a lot."""
    if abs(current) < 1e-9:
        return False
    return previous * current <= 0 or abs(previous) < 0.5 * abs(current)


def plan_sonic_move(segments):
    """Preserve the requested relative goals as SI segments for the ROS outlet."""
    if not isinstance(segments, list) or not 1 <= len(segments) <= MAX_SEGMENTS:
        raise MovePlanError("invalid_move_segments", "give 1 to %d segments" % MAX_SEGMENTS)
    planned, wire = [], []
    total = 0.0
    for index, segment in enumerate(segments, 1):
        if not isinstance(segment, dict):
            raise MovePlanError("invalid_move_segments", "segment %d is not an object" % index)
        forward = _number(segment.get("forward_m"), "forward_m")
        left = _number(segment.get("left_m"), "left_m")
        turn_deg = _number(segment.get("turn_deg"), "turn_deg")
        distance = math.hypot(forward, left)
        turn_rad = math.radians(turn_deg)
        if distance <= 0.04 and abs(turn_rad) <= 0.07:
            raise MovePlanError("direct_segment_below_odometry_tolerance")
        if distance > 2 or abs(turn_rad) > math.pi:
            raise MovePlanError("direct_segment_outside_sonic_envelope")
        speed = _number(segment.get("speed_m_s", 0.25), "speed_m_s")
        turn_speed = math.radians(_number(segment.get("turn_speed_deg_s", 25.0), "turn_speed_deg_s"))
        if speed <= 0 or turn_speed <= 0:
            raise MovePlanError("invalid_move_speed", "speed limits must be positive")
        speed = min(speed, SONIC_LIMITS["max"]["forward_m_s"])
        turn_speed = min(turn_speed, 0.8)
        seconds = max(distance / speed, abs(turn_rad) / turn_speed)
        total += seconds
        w = {"forward_m": forward, "left_m": left, "turn_rad": turn_rad,
             "speed_m_s": speed, "turn_speed_rad_s": turn_speed}
        wire.append(w)
        planned.append({"index": index, **w, "turn_deg": turn_deg, "nominal_duration_s": seconds,
                        "duration_s": seconds,
                        "speed": {"forward_m_s": forward / seconds, "left_m_s": left / seconds,
                                  "turn_deg_s": turn_deg / seconds}})
    if total > 120.0:
        raise MovePlanError("direct_duration_limit")
    x, y, yaw = 0.0, 0.0, 0.0
    for segment in wire:
        c, s = math.cos(yaw), math.sin(yaw)
        x += c * segment["forward_m"] - s * segment["left_m"]
        y += s * segment["forward_m"] + c * segment["left_m"]
        yaw = math.atan2(math.sin(yaw + segment["turn_rad"]), math.cos(yaw + segment["turn_rad"]))
    return {"controller": "sonic", "tracking": "odometry_pose", "segments": planned,
            "total_duration_s": total,
            "predicted_body_displacement": {"forward_m": x, "left_m": y, "turn_deg": math.degrees(yaw)},
            "warnings": ["duration_is_nominal_until_odometry_confirms_arrival"]}, wire


def plan_move(segments, controller="custom"):
    """Return ``(plan, wire_segments)`` or raise MovePlanError.

    ``segments`` are the model's objects: forward_m, left_m, turn_deg and the
    optional speed_m_s / turn_speed_deg_s. Amounts given together run at once
    and finish together, so forward plus turn is an arc. ``controller`` names
    the calibration: the joystick values only mean these speeds on that controller.
    """
    if controller == "sonic":
        return plan_sonic_move(segments)
    if not isinstance(segments, list) or not 1 <= len(segments) <= MAX_SEGMENTS:
        raise MovePlanError("invalid_move_segments", "give 1 to %d segments" % MAX_SEGMENTS)
    cal = calibration(controller)
    maximum, minimum, default = cal["max"], cal["min_reliable"], cal["default"]
    deadband = cal["deadband"]
    planned, wire, warnings = [], [], []
    if cal["measured"] is None:
        warnings.append(UNMEASURED_WARNING)
    previous = (0.0, 0.0, 0.0)
    total = 0.0
    for index, segment in enumerate(segments, 1):
        if not isinstance(segment, dict):
            raise MovePlanError("invalid_move_segments", "segment %d is not an object" % index)
        forward = _number(segment.get("forward_m"), "forward_m")
        left = _number(segment.get("left_m"), "left_m")
        turn = _number(segment.get("turn_deg"), "turn_deg")
        distance = math.hypot(forward, left)
        if distance < _EPS_M and abs(turn) < _EPS_DEG:
            raise MovePlanError("empty_move_segment", "segment %d moves less than 5 mm and turns less than 0.2 deg" % index)
        notes = []
        times = []
        if distance >= _EPS_M:
            requested = segment.get("speed_m_s")
            if requested is not None:
                speed = _number(requested, "speed_m_s")
                if speed <= 0:
                    raise MovePlanError("invalid_move_speed", "speed_m_s must be positive")
            elif forward >= abs(left):
                speed = default["forward_m_s"]
            elif forward <= -abs(left):
                speed = default["backward_m_s"]
            else:
                speed = default["lateral_m_s"]
            # The planar speed is shared along the direction of travel; each axis
            # must stay within its own limit.
            forward_limit = maximum["forward_m_s"] if forward >= 0 else maximum["backward_m_s"]
            caps = [speed]
            if abs(forward) >= _EPS_M:
                caps.append(forward_limit * distance / abs(forward))
            if abs(left) >= _EPS_M:
                caps.append(maximum["lateral_m_s"] * distance / abs(left))
            if min(caps) < speed - 1e-9:
                notes.append("speed_limited")
                speed = min(caps)
            times.append(distance / speed)
        if abs(turn) >= _EPS_DEG:
            requested = segment.get("turn_speed_deg_s")
            if requested is not None:
                rate = _number(requested, "turn_speed_deg_s")
                if rate <= 0:
                    raise MovePlanError("invalid_move_speed", "turn_speed_deg_s must be positive")
            else:
                rate = default["turn_deg_s"]
            if rate > maximum["turn_deg_s"]:
                notes.append("turn_speed_limited")
                rate = maximum["turn_deg_s"]
            times.append(abs(turn) / rate)
        body_s = max(times)
        speeds = (forward / body_s, left / body_s, turn / body_s)
        for value, floor, name in ((speeds[0], minimum["linear_m_s"], "forward"),
                                   (speeds[1], minimum["lateral_m_s"], "lateral"),
                                   (speeds[2], minimum["turn_deg_s"], "turn")):
            if 0 < abs(value) < floor:
                notes.append("low_speed_" + name)
        lag = max([cal["startup_lag_s"][name] for name, before, now in zip(
            ("forward", "lateral", "turn"), previous, speeds) if _starts(before, now)] or [0.0])
        duration = body_s + lag
        total += duration
        # Controller axes: lx and rx are positive to the right, ly forward.
        stick = {"lx": -_stick(speeds[1], maximum["lateral_m_s"], deadband) + 0.0,
                 "ly": _stick(speeds[0], maximum["forward_m_s"] if speeds[0] >= 0 else maximum["backward_m_s"],
                              deadband) + 0.0,
                 "rx": -_stick(math.radians(speeds[2]), math.radians(maximum["turn_deg_s"]), deadband) + 0.0}
        planned.append({"index": index, "forward_m": forward, "left_m": left, "turn_deg": turn,
                        "speed": {"forward_m_s": round(speeds[0], 3), "left_m_s": round(speeds[1], 3),
                                  "turn_deg_s": round(speeds[2], 2)},
                        "motion_s": round(body_s, 3), "startup_lag_s": round(lag, 3),
                        "duration_s": round(duration, 3), "stick": stick, "notes": notes})
        wire.append({**stick, "duration_s": round(duration, 3)})
        warnings.extend("segment %d: %s" % (index, note) for note in notes)
        previous = speeds
    if total > MAX_TOTAL_S:
        raise MovePlanError("move_too_long", "total duration above %d s" % MAX_TOTAL_S)
    net = predict_path({"x": 0.0, "y": 0.0, "yaw": 0.0}, planned)["end"]
    plan = {"segments": planned, "total_duration_s": round(total, 3),
            "predicted_body_displacement": {"forward_m": round(net["x"], 3), "left_m": round(net["y"], 3),
                                            "turn_deg": round(math.degrees(net["yaw"]), 1)},
            "warnings": warnings,
            "calibration": {"controller": controller,
                            **{key: cal[key] for key in ("policy", "measured", "startup_lag_s")}}}
    return plan, wire


def predict_path(pose, planned, samples_per_segment=24):
    """Nominal body motion of each segment from ``pose`` (map x, y, yaw rad).

    Returns sampled points, each segment's end pose and the final pose. The
    startup lag is assumed to be absorbed by the extra hold time, so the
    prediction is the requested amounts, not the raw stick integral.
    """
    x, y, yaw = float(pose["x"]), float(pose["y"]), float(pose["yaw"])
    points, ends = [(x, y, yaw)], []
    for segment in planned:
        forward, left, turn = segment["forward_m"], segment["left_m"], math.radians(segment["turn_deg"])
        steps = max(1, samples_per_segment)
        if "turn_rad" in segment:
            # SONIC tracks a relative pose endpoint in the segment's start frame.
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy = forward * c - left * s, forward * s + left * c
            for i in range(1, steps + 1):
                points.append((x + dx * i / steps, y + dy * i / steps, yaw + turn * i / steps))
            x, y, yaw = points[-1]
            ends.append({"index": segment["index"], "x": x, "y": y, "yaw": yaw})
            continue
        for _ in range(steps):
            # Midpoint heading keeps arcs accurate with few samples.
            heading = yaw + turn / steps / 2
            x += (forward * math.cos(heading) - left * math.sin(heading)) / steps
            y += (forward * math.sin(heading) + left * math.cos(heading)) / steps
            yaw += turn / steps
            points.append((x, y, yaw))
        ends.append({"index": segment["index"], "x": x, "y": y, "yaw": yaw})
    return {"points": points, "segment_ends": ends, "end": {"x": x, "y": y, "yaw": yaw}}
