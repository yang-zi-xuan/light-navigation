"""The two things this experiment takes from the sensor bridge.

In: the chest (phone) camera frame and when it arrived. Nothing from the lidar
is read for deciding: the pose the bridge attaches to a frame is dropped here.
Out: the direct-move outlet, the same open-loop channel `robot_move` uses. It
holds one joystick segment for a set time, then returns to neutral; it does
not plan and does not avoid obstacles.
"""
from __future__ import annotations

import base64
import json
import time
import uuid

DEFAULT_ENDPOINT = "ipc:///tmp/longan_codex_bridge.sock"


class Bridge:
    def __init__(self, endpoint=DEFAULT_ENDPOINT, owner=None):
        self.endpoint = endpoint
        # Stops are owner-scoped: this run can only ever cancel its own steps.
        self.owner = owner or "jev_drive_" + uuid.uuid4().hex[:12]

    def rpc(self, request, timeout_ms=1500):
        import zmq
        # A REQ socket is unusable after a timeout, so each call gets its own.
        socket = zmq.Context.instance().socket(zmq.REQ)
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt(zmq.SNDTIMEO, 250)
        socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
        socket.connect(self.endpoint)
        try:
            socket.send_string(request if isinstance(request, str) else json.dumps(request, allow_nan=False))
            reply = json.loads(socket.recv_string())
        except zmq.Again:
            # No answer in time: a motion request may or may not have been taken.
            return {"ok": False, "error": "bridge_unavailable", "transport_unknown": True}
        except (zmq.ZMQError, ValueError) as exc:
            return {"ok": False, "error": "bridge_error:" + type(exc).__name__, "transport_unknown": True}
        finally:
            socket.close(0)
        return reply if isinstance(reply, dict) else {"ok": False, "error": "invalid_bridge_reply"}

    def frame(self):
        """Newest chest camera picture: {"ok", "jpeg", "received_ns"} or {"ok": False, "error"}."""
        reply = self.rpc("phone_image")
        encoded = reply.get("jpeg_base64")
        if not encoded or not reply.get("ok"):
            return {"ok": False, "error": str(reply.get("error") or "no_image")}
        # When the bridge received the frame, on the monotonic clock this
        # process shares with it. The camera took the picture slightly earlier.
        received = reply.get("receive_time_ns")
        if isinstance(received, bool) or not isinstance(received, int):
            received = time.monotonic_ns()
        return {"ok": True, "jpeg": base64.b64decode(encoded), "received_ns": received}

    def outlet(self):
        """Whether a step can start now: (ready, reason).

        The bridge reports the outlet alongside the lidar state. The lidar part
        is looked at for one thing only: a pending lidar route would move the
        robot between Jev's steps, so the two must not run together.
        """
        state = self.rpc({"op": "lidar_state"}, 800)
        control = state.get("control") if isinstance(state.get("control"), dict) else {}
        if not control.get("available"):
            return False, str(control.get("reason") or state.get("error") or "actuator_bridge_not_seen")
        queue = state.get("waypoint_queue") if isinstance(state.get("waypoint_queue"), dict) else {}
        if queue.get("intermediates") or queue.get("final_goal") or isinstance(state.get("active_goal"), dict):
            return False, "lidar_route_pending"
        return True, None

    def step(self, request_id, wire_segments, plan, reason):
        """Start one open-loop step; the reply says whether it was accepted."""
        return self.rpc({
            "op": "manual_step", "owner_id": self.owner, "request_id": request_id, "map_session_id": "",
            "reason": reason, "segments": wire_segments, "plan": plan,
            # The joystick table of this experiment is the custom controller's; the
            # bridge refuses the step when the outlet drives the official one.
            "controller": "custom",
            # Files the bridge's own move record under this run.
            "archive_context": {"task_id": self.owner, "request_id": request_id, "tool": "jev_drive"},
        }, 4500)

    def query(self, request_id):
        return self.rpc({"op": "query_manual_step", "goal_id": request_id})

    def cancel(self, reason):
        """Stop whatever step of this run is active; harmless when none is."""
        return self.rpc({"op": "cancel_manual_step", "goal_id": "", "owner_id": self.owner, "reason": reason})
