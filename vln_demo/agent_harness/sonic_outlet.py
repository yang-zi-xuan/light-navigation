"""Local SONIC protocol and pelvis-frame hand target conversion."""

from __future__ import annotations

import json
import math
import os
import socket
import time


DEFAULT_SOCKET = "/tmp/g1_sonic_outlet.sock"
MAX_REPLY_BYTES = 256 * 1024
RPY_FIELDS = ("roll_deg", "pitch_deg", "yaw_deg")


def request(payload, timeout_ms=800):
    """Send one request. A lost reply never causes an implicit resend."""
    transmitted = False
    try:
        packet = (json.dumps(payload, allow_nan=False, separators=(",", ":")) + "\n").encode()
        deadline = time.monotonic() + timeout_ms / 1000
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
            connection.settimeout(timeout_ms / 1000)
            connection.connect(os.environ.get("G1_SONIC_SOCKET") or
                               os.environ.get("SONIC_CONTROL_SOCKET", DEFAULT_SOCKET))
            transmitted = True
            connection.sendall(packet)
            result = bytearray()
            while len(result) <= MAX_REPLY_BYTES and b"\n" not in result:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError
                connection.settimeout(remaining)
                part = connection.recv(4096)
                if not part:
                    break
                result.extend(part)
        line, newline, _ = result.partition(b"\n")
        if not newline or len(line) > MAX_REPLY_BYTES:
            raise ValueError("missing or oversized SONIC response")
        reply = json.loads(line)
        if not isinstance(reply, dict) or type(reply.get("ok")) is not bool:
            raise ValueError("invalid SONIC response")
        return reply
    except (OSError, ValueError, AttributeError):
        return {"ok": False, "accepted": False,
                "error": "sonic_reply_unavailable" if transmitted else "sonic_unavailable",
                "transport_unknown": transmitted}


def _vector(value, length):
    if (not isinstance(value, (list, tuple)) or len(value) != length or
            any(type(v) not in (float, int) or not math.isfinite(v) for v in value)):
        raise ValueError("sonic_hand_feedback_unavailable")
    return value


def _multiply(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [aw*bw - ax*bx - ay*by - az*bz, aw*bx + ax*bw + ay*bz - az*by,
            aw*by - ax*bz + ay*bw + az*bx, aw*bz + ax*by - ay*bx + az*bw]


def hand_target(args, outlet):
    """Resolve optional fixed-axis RPY and relative offsets in the pelvis frame."""
    position = [float(args[axis]) for axis in "xyz"]
    quaternion = None
    if all(key in args for key in RPY_FIELDS):
        roll, pitch, yaw = [math.radians(math.remainder(args[key], 360)) / 2 for key in RPY_FIELDS]
        qx = [math.cos(roll), math.sin(roll), 0, 0]
        qy = [math.cos(pitch), 0, math.sin(pitch), 0]
        qz = [math.cos(yaw), 0, 0, math.sin(yaw)]
        quaternion = _multiply(_multiply(qz, qy), qx)
    if args.get("relative"):
        side = (outlet.get("hands") or {}).get(args["side"]) or {}
        expected_feedback = "synthetic" if outlet.get("shadow") is True else "joint_fk"
        if side.get("feedback_source") != expected_feedback:
            raise ValueError("sonic_hand_feedback_unavailable")
        latest = side.get("measured_pose") or {}
        position = [goal + current for goal, current in zip(position, _vector(latest.get("position_m"), 3))]
        if quaternion is not None:
            measured = _vector(latest.get("orientation_wxyz"), 4)
            norm = math.hypot(*measured)
            if norm < 1e-8:
                raise ValueError("sonic_hand_feedback_unavailable")
            quaternion = _multiply(quaternion, [v / norm for v in measured])
    target = {"side": args["side"], "position_m": position}
    if quaternion is not None:
        target["orientation_wxyz"] = quaternion
    if "speed_m_s" in args:
        target["speed_m_s"] = args["speed_m_s"]
    return target


def _spatial_vector(value, size):
    if (not isinstance(value, list) or len(value) != size or
            any(type(v) not in (int, float) or not math.isfinite(v) for v in value)):
        raise ValueError("invalid_spatial_palm_geometry")
    return value


def _unit_quaternion(value):
    quat = _spatial_vector(value, 4)
    if abs(math.hypot(*quat) - 1) > 1e-5:
        raise ValueError("invalid_spatial_palm_geometry")
    return quat


def _rotation_distance(a, b):
    # A quaternion and its negative describe the same wrist orientation.
    dot = abs(sum(x*y for x, y in zip(a, b)) / (math.hypot(*a) * math.hypot(*b)))
    return 2 * math.acos(min(1., dot))


def _conjugate(q):
    return [q[0], -q[1], -q[2], -q[3]]


def _current_contact(contact, palm, wrist, live_position, live_wrist):
    # Offset expressed in pelvis axes at capture. Rotate it with the wrist,
    # then anchor it at the currently measured palm.
    rotation = _multiply(live_wrist, _conjugate(wrist))
    norm = math.hypot(*rotation)
    rotation = [v / norm for v in rotation]
    offset = [0., *(c - p for c, p in zip(contact, palm))]
    rotated = _multiply(_multiply(rotation, offset), _conjugate(rotation))
    return [p + d for p, d in zip(live_position, rotated[1:])]


def spatial_hand_target(args, step, outlet):
    """Compare the frozen spatial solution to live joint FK before sending it."""
    spec = args["spatial_target"]
    side = args["side"]
    source = step.get("sample")
    tick = source.get("joint_tick") if isinstance(source, dict) else None
    if (step.get("frame") != "body/pelvis" or step.get("name") != spec["name"] or
            type(tick) is not int or not 0 <= tick < 2**32 or
            not isinstance(source.get("feedback_epoch"), str) or not source["feedback_epoch"]):
        raise ValueError("invalid_spatial_palm_sample")
    after = spec.get("after_sample")
    if after is not None:
        if source["feedback_epoch"] != after["feedback_epoch"]:
            raise ValueError("feedback_epoch_changed")
        if not 0 < (tick - after["joint_tick"]) % 2**32 < 2**31:
            raise ValueError("new_arm_sample_required")
    distance = step.get("distance_m")
    if type(distance) not in (int, float) or not math.isfinite(distance) or distance < 0:
        raise ValueError("invalid_spatial_palm_geometry")
    contact = _spatial_vector(step.get("contact_position_m"), 3)
    waypoint = _spatial_vector(step.get("waypoint_position_m"), 3)
    if abs(math.dist(contact, waypoint) - distance) > 1e-6:
        raise ValueError("invalid_spatial_palm_geometry")
    if step.get("status") == "within_tolerance" and distance <= spec["tolerance_m"]:
        observed = step.get("sonic_palm_measurement")
        if not isinstance(observed, dict) or observed.get("side") != side:
            raise ValueError("invalid_spatial_palm_measurement")
        palm = _spatial_vector(observed.get("position_m"), 3)
        wrist = _unit_quaternion(observed.get("orientation_wxyz"))
        data = None
    elif step.get("status") == "advance" and distance > spec["tolerance_m"]:
        target = step.get("sonic_palm_target")
        if not isinstance(target, dict) or target.get("side") != side:
            raise ValueError("invalid_spatial_palm_target")
        palm = _spatial_vector(target.get("measured_position_m"), 3)
        goal = _spatial_vector(target.get("position_m"), 3)
        translation = _spatial_vector(step.get("translation_m"), 3)
        wrist = _unit_quaternion(target.get("measured_orientation_wxyz"))
        goal_wrist = _unit_quaternion(target.get("orientation_wxyz"))
        scale = min(1., spec["max_step_m"] / distance)
        expected = [(w - c) * scale for w, c in zip(waypoint, contact)]
        if (math.dist(goal, [p+d for p, d in zip(palm, translation)]) > 1e-6 or
                math.dist(translation, expected) > 1e-6 or
                _rotation_distance(wrist, goal_wrist) > 1e-5):
            raise ValueError("invalid_spatial_palm_geometry")
        data = {"side": side, "position_m": goal, "orientation_wxyz": goal_wrist}
        if "speed_m_s" in args:
            data["speed_m_s"] = args["speed_m_s"]
    else:
        raise ValueError("invalid_spatial_palm_target")
    hand = (outlet.get("hands") or {}).get(side) or {}
    live = hand.get("measured_pose") or {}
    live_tick = hand.get("feedback_sample_tick")
    if (hand.get("feedback_source") != "joint_fk" or live.get("frame_id") != "pelvis" or
            live.get("reference_point") != "sonic_palm" or type(live_tick) is not int or
            not 0 <= live_tick < 2**32):
        raise ValueError("sonic_joint_feedback_unavailable")
    if (live_tick - tick) % 2**32 >= 2**31:
        raise ValueError("sonic_joint_feedback_behind_spatial_sample")
    live_position = _spatial_vector(live.get("position_m"), 3)
    live_wrist = _unit_quaternion(live.get("orientation_wxyz"))
    if math.dist(palm, live_position) > .01 or _rotation_distance(wrist, live_wrist) > math.radians(5):
        raise ValueError("spatial_palm_pose_changed")
    if data is None:
        point = _current_contact(contact, palm, wrist, live_position, live_wrist)
        if math.dist(point, waypoint) > spec["tolerance_m"]:
            raise ValueError("spatial_contact_outside_tolerance")
    elif math.dist(live_position, data["position_m"]) > spec["max_step_m"] + .001:
        raise ValueError("spatial_step_exceeds_current_clearance")
    return data
