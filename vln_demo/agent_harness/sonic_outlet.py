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
