"""Client for the local Unitree G1 arm trajectory planner."""

import json
import os
import socket

DEFAULT_SOCKET = "/tmp/g1_arm_ik.sock"
BACKEND = "unitree_g1_29"
MAX_MESSAGE = 256 * 1024


def _request(message, timeout):
    from .arm_plan import ArmPlanError

    path = os.environ.get("G1_ARM_IK_SOCKET", DEFAULT_SOCKET)
    try:
        data = json.dumps(message, allow_nan=False).encode() + b"\n"
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as stream:
            stream.settimeout(timeout)
            stream.connect(path)
            stream.sendall(data)
            with stream.makefile("rb") as response:
                line = response.readline(MAX_MESSAGE + 1)
        result = json.loads(line) if len(line) <= MAX_MESSAGE and line.endswith(b"\n") else None
        if not isinstance(result, dict):
            raise ValueError("invalid worker response")
    except (OSError, ValueError) as exc:
        raise ArmPlanError("official_ik_unavailable", str(exc)) from exc
    if not result.get("ok"):
        raise ArmPlanError(result.get("error", "official_ik_failed"), result.get("detail", ""),
                           **result.get("facts", {}))
    return result


def request_health():
    from .arm_plan import ArmPlanError

    if _request({"op": "health"}, timeout=1.0).get("backend") != BACKEND:
        raise ArmPlanError("official_ik_unavailable", "unexpected solver backend")
    return True


def request_plan(end_effector, q_command, side, target, relative=False, speed_m_s=None,
                 orientation_rpy_rad=None, correction=False):
    reply = _request({"op": "plan", "end_effector": end_effector, "q_command": q_command,
                      "side": side, "target": target, "relative": relative, "speed_m_s": speed_m_s,
                      "orientation_rpy_rad": orientation_rpy_rad, "correction": correction}, timeout=30.0)
    return reply["plan"]
