"""Radar-executed map targets. Transport retries query IDs; never re-send motion."""
from __future__ import annotations
import asyncio
import math
import time
import uuid


def transient_api_error(exc):
    # Reference initialization wraps SDK failures with its own public error.
    seen = set()
    while exc is not None and id(exc) not in seen:
        seen.add(id(exc))
        name = type(exc).__name__
        status = getattr(exc, "status_code", None)
        if (name in {"APIConnectionError", "APITimeoutError", "RateLimitError", "ConnectError", "ReadTimeout", "ConnectTimeout"}
                or status in {408, 409, 429} or isinstance(status, int) and status >= 500):
            return True
        exc = getattr(exc, "__cause__", None)
    return False


class LidarClient:
    def __init__(self, owner_id, request=None):
        self.owner_id = owner_id
        if request is None:
            from .vln_stick import bridge_request
            request = lambda payload: bridge_request(payload, timeout_ms=5000)
        self._request = request
        self.dispatched = False
        self.goal_id = None
        self.last_accepted_goal_id = None
        self.unresolved_goal_id = None
        self.unresolved_binding = None

    async def rpc(self, operation, **arguments):
        try:
            return await asyncio.to_thread(self._request, {"op": operation, **arguments})
        except Exception as exc:
            return {"ok": False, "error": type(exc).__name__ + ": " + str(exc)}

    async def state(self):
        return await self.rpc("lidar_state")

    async def reconcile(self):
        if self.unresolved_goal_id is None:
            return {"ok": True, "found": True}
        result = await self.rpc("query_lidar_goal", goal_id=self.unresolved_goal_id)
        # A reachable manager can fence an unknown ID before a delayed submit
        # arrives. This resolves a lost submission without ever resending it.
        if result.get("found") is False:
            await self.rpc("cancel_lidar_goal", owner_id=self.owner_id,
                           goal_id=self.unresolved_goal_id, reason="fence_unknown_goal_receipt")
            result = await self.rpc("query_lidar_goal", goal_id=self.unresolved_goal_id)
        if result.get("found") is True:
            if result.get("accepted") is True:
                self.last_accepted_goal_id = self.unresolved_goal_id
            self.unresolved_goal_id = None
            self.unresolved_binding = None
        return result

    async def submit_wait(self, arguments, binding, deadline=math.inf, on_event=None):
        result = await self.submit(arguments, binding)
        while result.get("command_outcome_unknown") and time.monotonic() < deadline:
            reconciled = await self.reconcile()
            if on_event is not None:
                on_event(reconciled)
            if reconciled.get("found") is True:
                if reconciled.get("status") == "cancelled" or reconciled.get("accepted") is False:
                    # This is a rejection, not an accepted new decision round.
                    return {**reconciled, "ok": False, "accepted": False,
                            "error": "goal_cancelled_during_reconciliation"}
                return reconciled
            await asyncio.sleep(min(1.0, max(0, deadline - time.monotonic())))
        if result.get("command_outcome_unknown"):
            return {**result, "accepted": False, "error": "navigation_deadline"}
        return result

    async def submit(self, arguments, binding):
        if self.unresolved_goal_id is not None:
            return {"ok": False, "accepted": False, "error": "goal_receipt_unknown",
                    "command_outcome_unknown": True, "goal_id": self.unresolved_goal_id}
        binding = binding or {}
        x, y, yaw = arguments.get("x"), arguments.get("y"), arguments.get("yaw_deg")
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
               for v in [x, y] + ([] if yaw is None else [yaw])):
            return {"ok": False, "accepted": False, "error": "invalid_goal"}
        goal_id = uuid.uuid4().hex
        self.goal_id = goal_id
        self.dispatched = True
        # The thread-backed RPC may still reach the manager after this task's
        # deadline/cancellation. Track the ID before awaiting any transport.
        self.unresolved_goal_id = goal_id
        self.unresolved_binding = dict(binding)
        result = await self.rpc("set_lidar_goal", owner_id=self.owner_id, goal_id=goal_id,
                                map_session_id=binding.get("map_session_id") or "", control_epoch=binding.get("control_epoch") or 0,
                                x=float(x), y=float(y), has_yaw=yaw is not None,
                                yaw=0.0 if yaw is None else math.radians(yaw), reason=arguments.get("reason", ""))
        # Only a definitive manager reply determines rejection. Any transport
        # ambiguity is reconciled by the SAME id and is never submitted again.
        if result.get("accepted") is None or result.get("error") in {"bridge_unavailable", "navigation_service_timeout", "navigation_service_unavailable"}:
            result = await self.rpc("query_lidar_goal", goal_id=goal_id)
            if not result.get("found", result.get("accepted") is not None):
                self.unresolved_goal_id = goal_id
                self.unresolved_binding = dict(binding)
                result = {"ok": False, "accepted": False, "command_outcome_unknown": True,
                          "error": "goal_receipt_unknown", "reconciliation": result}
        if result.get("status") in {"cancelled", "superseded"}:
            result = {**result, "ok": False, "accepted": False, "error": "goal_cancelled_during_reconciliation"}
        if result.get("accepted") is True:
            self.last_accepted_goal_id = goal_id
        if not result.get("command_outcome_unknown"):
            self.unresolved_goal_id = self.unresolved_binding = None
        return {**result, "goal_id": goal_id}

    async def handoff(self):
        """End model planning without revoking an acknowledged radar goal.

        Only an unresolved submission is fenced by its own ID: it must not
        start later after the caller has lost its receipt. Never cancel the
        whole owner here, which could revoke an earlier acknowledged goal.
        This is an audit receipt, not a claim that the goal is still moving.
        """
        result = {"ok": True, "execution_owner": "lidar", "automatic_cancel": False,
                  "request_dispatched": self.dispatched,
                  "last_accepted_goal_id": self.last_accepted_goal_id}
        if self.unresolved_goal_id is not None:
            goal_id = self.unresolved_goal_id
            fence = await self.rpc("cancel_lidar_goal", owner_id=self.owner_id,
                                   goal_id=goal_id, reason="fence_unknown_goal_on_handoff")
            result.update(ok=bool(fence.get("ok")), unresolved_goal_id=goal_id,
                          unresolved_fence=fence)
            if fence.get("ok"):
                self.unresolved_goal_id = self.unresolved_binding = None
        return result

    async def cancel(self, reason):
        if not self.dispatched:
            return {"ok": True, "cancelled": False, "reason": "no_task_goal"}
        explicit = None
        if self.unresolved_goal_id is not None:
            explicit = await self.rpc("cancel_lidar_goal", owner_id=self.owner_id,
                                      goal_id=self.unresolved_goal_id, reason=reason)
            if explicit.get("ok"):
                self.unresolved_goal_id = self.unresolved_binding = None
        result = await self.rpc("cancel_lidar_goal", owner_id=self.owner_id, goal_id="", reason=reason)
        if explicit is not None:
            result = {**result, "unresolved_cancellation": explicit}
            if not explicit.get("ok"):
                result.update(ok=False, command_outcome_unknown=True)
        return result
