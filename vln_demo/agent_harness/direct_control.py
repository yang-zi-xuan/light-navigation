"""Bounded, idempotent direct-motion receipts; independent of ROS and models."""
import copy
import math
import threading
import uuid

# Longest step accepted, seconds: a numeric sanity bound, not a motion policy.
# The caller chooses the duration; takeover, cancel and stop end it early.
DIRECT_DURATION_MAX_S = 3600.0


class DirectControl:
    """Serialize callers, fence lost receipts, and invalidate manual-era decisions.

    The callbacks execute under ``lock``. Publishing must use the same lock so
    a sampled command cannot be emitted after a manual takeover or cancellation.
    IDs are never evicted during a bridge session: a full ledger fails closed.
    """

    def __init__(self, execute, stop, status, lock=None, capacity=4096):
        self.execute = execute
        self.stop = stop
        self.output_status = status
        self.lock = lock or threading.RLock()
        self.session_id = uuid.uuid4().hex
        self.epoch = 0
        self.manual = False
        self.manual_reason = None
        self.capacity = capacity
        self.receipts = {}
        self.closed_owners = set()
        self.active_id = None

    @staticmethod
    def _identity(value):
        return isinstance(value, str) and 0 < len(value) <= 128

    def _refresh(self):
        output = self.output_status()
        if self.active_id is not None and not output.get("active"):
            record = self.receipts[self.active_id]
            if record["result"].get("command_outcome_unknown"):
                # Inactive output is not evidence that a failed dispatch was
                # rejected, accepted, or completed. Retain uncertainty until
                # an explicit cancellation fences this ID.
                record["result"].update(active=False, output_inactive=True)
            else:
                record["result"].update(status="completed", active=False,
                                        completion_reason="command_deadline")
                self.active_id = None
        return output

    def state(self):
        with self.lock:
            output = self._refresh()
            record = self.receipts.get(self.active_id, {}).get("result", {})
            return dict(output, bridge_session_id=self.session_id,
                        control_epoch=self.epoch, manual_latched=self.manual,
                        manual_reason=self.manual_reason, direct_protocol=1,
                        active_request_id=self.active_id,
                        owner_id=record.get("owner_id"))

    def _finish(self, reason):
        if self.active_id is not None:
            self._mark_cancelled(self.receipts[self.active_id]["result"], reason)
            self.active_id = None

    @staticmethod
    def _mark_cancelled(result, reason):
        if result.get("command_outcome_unknown"):
            result.update(command_outcome_unknown=False, dispatch_outcome_unknown=True)
        result.update(status="cancelled", active=False, reason=reason)

    def set_manual(self, reason):
        with self.lock:
            manual = reason is not None
            if manual != self.manual:
                self.epoch += 1
                self.manual = manual
                if manual:
                    self._finish(reason)
                    self.stop()
            self.manual_reason = reason

    def interrupt(self, reason="legacy_stop"):
        with self.lock:
            self.epoch += 1
            self._finish(reason)
            return self.stop()

    def submit(self, payload):
        with self.lock:
            owner, request_id = payload.get("owner_id"), payload.get("request_id")
            if not self._identity(owner) or not self._identity(request_id):
                return {"ok": False, "accepted": False, "error": "invalid_identity"}
            self._refresh()
            fingerprint = {key: payload.get(key) for key in (
                "owner_id", "bridge_session_id", "control_epoch", "lx", "ly", "rx", "duration_s")}
            previous = self.receipts.get(request_id)
            if previous is not None:
                if previous["owner_id"] != owner or (
                        previous["fingerprint"] is not None and previous["fingerprint"] != fingerprint):
                    return {"ok": False, "accepted": False, "error": "request_id_conflict"}
                return dict(copy.deepcopy(previous["result"]), replayed=True)
            if owner in self.closed_owners:
                return {"ok": False, "accepted": False, "error": "owner_closed"}
            if len(self.receipts) >= self.capacity:
                return {"ok": False, "accepted": False, "error": "receipt_capacity"}
            if (payload.get("bridge_session_id") != self.session_id or
                    type(payload.get("control_epoch")) is not int or
                    payload["control_epoch"] != self.epoch):
                return {"ok": False, "accepted": False, "error": "control_changed"}
            if self.manual:
                return {"ok": False, "accepted": False, "error": self.manual_reason}
            values = [payload.get(key) for key in ("lx", "ly", "rx", "duration_s")]
            if (any(isinstance(v, bool) or not isinstance(v, (float, int)) or
                    not math.isfinite(v) for v in values) or
                    any(abs(v) > 1 for v in values[:3]) or not 0.1 <= values[3] <= DIRECT_DURATION_MAX_S):
                return {"ok": False, "accepted": False, "error": "invalid_direct_command"}
            if self.active_id is not None:
                active = self.receipts[self.active_id]
                if active["result"].get("command_outcome_unknown"):
                    return {"ok": False, "accepted": False, "error": "command_receipt_unknown",
                            "command_outcome_unknown": True, "request_id": self.active_id}
                if active["owner_id"] != owner:
                    return {"ok": False, "accepted": False, "error": "owner_conflict"}
            elif self.output_status().get("active"):
                return {"ok": False, "accepted": False, "error": "legacy_command_active"}
            base = {"owner_id": owner, "request_id": request_id,
                    "bridge_session_id": self.session_id, "control_epoch": self.epoch}
            # Store before dispatch: an exception may follow a successful publish.
            record = {"owner_id": owner, "fingerprint": fingerprint,
                      "result": dict(base, ok=False, accepted=False,
                                     command_outcome_unknown=True, status="unknown")}
            self.receipts[request_id] = record
            try:
                result = self.execute(dict(payload), duration_min=0.1, duration_max=DIRECT_DURATION_MAX_S)
            except Exception as exc:
                record["result"]["error"] = type(exc).__name__ + ": " + str(exc)
                self._finish("superseded_by_unknown_command")
                self.active_id = request_id
                return copy.deepcopy(record["result"])
            if result.get("accepted"):
                self._finish("superseded")
                self.active_id = request_id
            record["result"] = dict(result, **base, active=bool(result.get("accepted")),
                                    status="executing" if result.get("accepted") else "rejected")
            return copy.deepcopy(record["result"])

    def query(self, payload):
        with self.lock:
            if not self._identity(payload.get("owner_id")) or not self._identity(payload.get("request_id")):
                return {"ok": False, "found": False, "error": "invalid_identity"}
            self._refresh()
            record = self.receipts.get(payload.get("request_id"))
            if record is None or record["owner_id"] != payload.get("owner_id"):
                return {"ok": True, "found": False}
            return dict(copy.deepcopy(record["result"]), found=True)

    def cancel(self, payload):
        with self.lock:
            owner = payload.get("owner_id")
            request_id = payload.get("request_id", "")
            if not self._identity(owner) or (request_id != "" and not self._identity(request_id)):
                return {"ok": False, "error": "invalid_identity"}
            self._refresh()
            record = self.receipts.get(request_id)
            if record is not None and record["owner_id"] != owner:
                return {"ok": False, "error": "owner_conflict"}
            if request_id and record is None:
                if len(self.receipts) >= self.capacity:
                    return {"ok": False, "error": "receipt_capacity"}
                self.receipts[request_id] = {
                    "owner_id": owner, "fingerprint": None,
                    "result": {"ok": False, "accepted": False, "status": "cancelled",
                               "error": "request_fenced", "active": False,
                               "owner_id": owner, "request_id": request_id,
                               "bridge_session_id": self.session_id, "control_epoch": self.epoch}}
            if not request_id:
                if len(self.closed_owners) >= self.capacity and owner not in self.closed_owners:
                    return {"ok": False, "error": "owner_capacity"}
                self.closed_owners.add(owner)
            active = self.receipts.get(self.active_id)
            owns_active = bool(active and active["owner_id"] == owner and
                               (not request_id or request_id == self.active_id))
            stopped = owns_active and bool(self.output_status().get("active"))
            if stopped:
                try:
                    stop_result = self.stop()
                except Exception as exc:
                    return {"ok": False, "error": "stop_failed", "detail": str(exc),
                            "command_outcome_unknown": True}
                if isinstance(stop_result, dict) and not stop_result.get("ok"):
                    return {"ok": False, "error": "stop_failed", "result": stop_result,
                            "command_outcome_unknown": True}
            if owns_active:
                self._finish(payload.get("reason", "owner_cancelled"))
            # A dispatch with a lost receipt may already have expired locally.
            # Fencing resolves future motion, not its historical acceptance.
            for saved_id, saved in self.receipts.items():
                if (saved["owner_id"] == owner and (not request_id or saved_id == request_id)
                        and saved["result"].get("command_outcome_unknown")):
                    self._mark_cancelled(saved["result"], payload.get("reason", "owner_cancelled"))
            return {"ok": True, "cancelled": stopped, "stopped": stopped,
                    "fenced": True, "owner_closed": not bool(request_id),
                    "owner_id": owner, "request_id": request_id}
