"""Client of the arm outlet process for the tool bridge (Python 3.8 compatible).

The arm outlet (``g1_arm_sdk_node``) is the only process that publishes arm
commands; it serves JSON datagrams on a local Unix socket and enforces every
limit itself. This module only forwards requests: no ROS interface, no
kinematics, no publisher. Each call opens its own socket, so calls from several
bridge threads never wait for each other and a stop is never queued behind
another request.
"""
from __future__ import annotations

import json
import math
import os
import socket
import threading
import time

SOCKET_PATH = os.getenv("G1_ARM_OUTLET_SOCKET", "/tmp/g1_arm_outlet.sock")
# Operations that change what the arms do; the bridge treats them as motion writes.
ARM_STEP_OPS = frozenset({"arm_step", "arm_step_query", "arm_step_cancel"})
ARM_STEP_MAX_TRANSLATION_M = 0.10
ARM_STEP_MAX_TURN_DEG = 10.0
# A step query renews the finite SDK command's client heartbeat.
ARM_WRITES = frozenset({"arm_engage", "arm_move", "arm_cancel", "arm_release"}) | ARM_STEP_OPS
ARM_OPS = frozenset({"arm_state", "arm_query"}) | ARM_WRITES
_OUTLET_OPS = {"arm_state": "status", "arm_engage": "engage", "arm_move": "move",
               "arm_query": "query", "arm_cancel": "cancel", "arm_release": "release"}
_FORWARDED = ("owner", "id", "reason", "start", "points", "dt", "force", "pelvis_target")
_MAX_DATAGRAM = 60000


def valid_arm_step(forward_m, left_m, turn_deg):
    axes = (forward_m, left_m, turn_deg)
    return (all(type(value) in (int, float) for value in axes) and any(axes)
            and abs(forward_m) <= ARM_STEP_MAX_TRANSLATION_M and abs(left_m) <= ARM_STEP_MAX_TRANSLATION_M
            and abs(turn_deg) <= ARM_STEP_MAX_TURN_DEG
            and math.hypot(forward_m, left_m) <= ARM_STEP_MAX_TRANSLATION_M + 1e-9)


class ArmOutletClient:
    def __init__(self, path=None, timeout_s=0.6):
        self.path = path or SOCKET_PATH
        self.timeout_s = float(timeout_s)
        self._sequence = int(time.time() * 1000) % 1000000000
        self._lock = threading.Lock()

    def _next(self):
        with self._lock:
            self._sequence += 1
            return self._sequence

    def call(self, request, timeout_s=None):
        """Send one request and wait for its reply. Nothing is retried."""
        message = dict(request, v=1, seq=self._next())
        data = json.dumps(message, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
        if len(data) > _MAX_DATAGRAM:
            return {"ok": False, "accepted": False, "error": "arm_request_too_large", "dispatched": False}
        deadline = time.monotonic() + (self.timeout_s if timeout_s is None else float(timeout_s))
        client = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            # An abstract autobound address: the outlet needs somewhere to answer,
            # and nothing is left in the filesystem.
            client.bind("")
            try:
                client.connect(self.path)
                client.send(data)
            except OSError:
                # No outlet is listening: nothing was sent, nothing can be moving because of this call.
                return {"ok": False, "accepted": False, "error": "arm_outlet_unavailable", "dispatched": False}
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return {"ok": False, "error": "arm_outlet_timeout", "outcome_unknown": True}
                client.settimeout(remaining)
                try:
                    reply = json.loads(client.recv(65536).decode("utf-8"))
                except socket.timeout:
                    return {"ok": False, "error": "arm_outlet_timeout", "outcome_unknown": True}
                except (OSError, ValueError):
                    return {"ok": False, "error": "arm_outlet_reply_invalid", "outcome_unknown": True}
                if isinstance(reply, dict) and reply.get("seq") == message["seq"]:
                    return reply
        finally:
            client.close()

    def request(self, payload):
        """One bridge operation (``arm_*``) against the outlet."""
        op = payload.get("op")
        if op not in _OUTLET_OPS:
            return {"ok": False, "error": "unknown_arm_operation"}
        request = {"op": _OUTLET_OPS[op]}
        for key in _FORWARDED:
            if key in payload:
                request[key] = payload[key]
        reply = self.call(request)
        reply.pop("v", None)
        reply.pop("seq", None)
        reply.pop("op", None)
        return reply

    def summary(self):
        """Compact arm state for robot_status, or why there is none."""
        reply = self.call({"op": "status"}, timeout_s=0.3)
        arm = reply.get("arm") if isinstance(reply, dict) else None
        if not isinstance(arm, dict):
            return {"available": False, "reason": reply.get("error", "arm_outlet_unavailable")}
        return arm
