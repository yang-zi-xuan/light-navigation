"""Hold writes received while the lidar group restarts and replay them afterwards.

The lidar navigation group restarts as a whole on a localization fault. Its
services vanish for a few seconds and the queue node then waits for the first
pose of the new map session before it restores the persisted route. The bridge
currently offers only stops here: a stop answered with ``status=deferred`` is
replayed once the queue is back, so a restored route cannot start walking after
the model stopped it. New points are refused while the group is down, because
direct moves keep working meanwhile and a late point would target a position
computed before the robot moved. No ROS here: the bridge owns the transport and
decides when a replay may run.
"""
import copy
import time

WRITE_OPS = frozenset({"set_lidar_goal", "manage_lidar_queue", "manage_lidar_queue_v2", "cancel_lidar_goal"})


def request_key(payload):
    if not isinstance(payload, dict):
        return ""
    return payload.get("goal_id") or payload.get("request_id") or ""


class DeferredWrites:
    def __init__(self, clock=time.monotonic, capacity=32, max_age_s=30.0):
        self.clock = clock
        self.capacity = capacity
        self.max_age_s = max_age_s
        self.entries = []
        self.by_key = {}
        self.expired_count = 0
        self.replayed_count = 0

    # ---- intake -----------------------------------------------------------------
    def offer(self, payload, session):
        """Hold one write; identical retries replay their receipt, edits conflict."""
        op = payload.get("op")
        if op not in WRITE_OPS:
            return {"ok": False, "accepted": False, "error": "unknown_navigation_operation", "dispatched": False}
        now = self.clock()
        self.expire(now)
        if op == "cancel_lidar_goal":
            return self._offer_cancel(payload, session, now)
        key = request_key(payload)
        if not key:
            return {"ok": False, "accepted": False, "error": "invalid_request_identity", "dispatched": False}
        held = self.by_key.get(key)
        if held is not None:
            if held["payload"] == payload:
                return {**self.receipt(held), "replayed": True}
            return {"ok": False, "accepted": False, "error": "request_id_conflict", "deferred": True,
                    "dispatched": False}
        if len(self.pending()) >= self.capacity:
            return {"ok": False, "accepted": False, "error": "deferral_capacity", "dispatched": False,
                    "deferred": False, "reason": "navigation_restarting"}
        entry = self._entry(payload, session, now)
        self.entries.append(entry)
        self.by_key[key] = entry
        return self.receipt(entry)

    def _offer_cancel(self, payload, session, now):
        owner = payload.get("owner_id", "")
        target = payload.get("goal_id", "")
        dropped = 0
        for entry in self.entries:
            if (entry["status"] == "pending" and entry["owner"] == owner
                    and entry["payload"].get("op") != "cancel_lidar_goal"
                    and (not target or entry["key"] == target)):
                entry["status"] = "cancelled"
                entry["result"] = {"ok": True, "accepted": False, "cancelled": True, "status": "cancelled",
                                   "reason": payload.get("reason") or "cancelled_before_replay",
                                   "deferred": True, "request_id": entry["key"], "goal_id": entry["key"]}
                dropped += 1
        # The cancel itself is replayed too: a restored route of this owner must
        # not start walking after the restart because the stop arrived early.
        entry = self._entry(payload, session, now)
        entry["key"] = ""
        self.entries.append(entry)
        return {"ok": True, "cancelled": dropped > 0, "deferred": True, "status": "deferred",
                "deferred_cancelled": dropped, "reason": "navigation_restarting",
                "goal_id": target, "owner_id": owner, "map_session_id": session}

    def _entry(self, payload, session, now):
        return {"key": request_key(payload), "payload": copy.deepcopy(payload),
                "owner": payload.get("owner_id", ""), "session": session, "received": now,
                "status": "pending", "result": None}

    # ---- bookkeeping ----------------------------------------------------------------
    def pending(self):
        return [entry for entry in self.entries if entry["status"] == "pending"]

    def has_pending(self):
        return any(entry["status"] == "pending" for entry in self.entries)

    def expire(self, now=None):
        now = self.clock() if now is None else now
        count = 0
        for entry in self.entries:
            if entry["status"] == "pending" and now - entry["received"] > self.max_age_s:
                entry["status"] = "expired"
                entry["result"] = {"ok": False, "accepted": False, "status": "rejected",
                                   "error": "deferred_expired", "reason": "navigation_restart_timeout",
                                   "deferred": True, "request_id": entry["key"], "goal_id": entry["key"],
                                   "dispatched": False}
                count += 1
        self.expired_count += count
        return count

    def complete(self, entry, result):
        """Record the lidar's answer to a replayed write."""
        entry["status"] = "replayed"
        entry["result"] = {**result, "deferred": True, "replayed_after_restart": True,
                           "deferred_wait_s": round(max(0.0, self.clock() - entry["received"]), 2),
                           "original_map_session_id": entry["session"]}
        self.replayed_count += 1
        return entry["result"]

    def receipt(self, entry):
        if entry["result"] is not None:
            return copy.deepcopy(entry["result"])
        pending = self.pending()
        position = next((index for index, item in enumerate(pending) if item is entry), None)
        return {"ok": True, "accepted": True, "status": "deferred", "deferred": True,
                "reason": "navigation_restarting", "request_id": entry["key"], "goal_id": entry["key"],
                "owner_id": entry["owner"], "map_session_id": entry["session"],
                "deferred_position": position, "deferred_age_s": round(max(0.0, self.clock() - entry["received"]), 2),
                "deferred_deadline_s": round(max(0.0, self.max_age_s - (self.clock() - entry["received"])), 2)}

    def query(self, key):
        """Receipt for a held or expired write; None once the lidar owns it or if unknown."""
        if not key:
            return None
        entry = self.by_key.get(key)
        if entry is None:
            return None
        self.expire()
        if entry["status"] == "replayed":
            return None
        return {**self.receipt(entry), "found": True, "deferred_status": entry["status"]}

    def replay_metadata(self, key):
        entry = self.by_key.get(key) if key else None
        if entry is None or entry["status"] != "replayed":
            return None
        return {name: entry["result"][name] for name in (
            "replayed_after_restart", "deferred_wait_s", "original_map_session_id")
            if name in entry["result"]}

    def summary(self):
        self.expire()
        return {"pending": len(self.pending()), "expired": self.expired_count,
                "replayed": self.replayed_count,
                "pending_ids": [entry["key"] for entry in self.pending() if entry["key"]][:8]}
