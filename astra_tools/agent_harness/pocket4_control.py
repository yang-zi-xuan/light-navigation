"""Pocket 4 gimbal state and view targets for the ROS bridge.

Positive pan looks left, positive tilt looks up, and zero is the installed
forward direction.
"""
from __future__ import annotations

import copy
import math
import threading
import time

from .pocket_view import RELATIVE_VIEW_FIELDS, finite_number as _finite, valid_targets

try:
    from sensor_hub_msgs.msg import Pocket4State
    _INTERFACE_ERROR = None
except Exception as exc:  # A missing overlay must not disable other sensors.
    Pocket4State = None
    _INTERFACE_ERROR = str(exc)

try:
    from sensor_hub_msgs.srv import SetPocket4View
except ImportError:
    SetPocket4View = None


VIEW_FIELDS = {"pan_deg": "pan_writable", "tilt_deg": "tilt_writable", "zoom_ratio": "zoom_writable"}


class Pocket4Controller:
    def __init__(self, node, cfg):
        self.topic = cfg.pocket4_state_topic
        self.freshness_ms = float(cfg.pocket4_state_freshness_ms)
        self._node = node
        self._lock = threading.Lock()
        self._record = None
        self._subscription = None
        self._view_client = None
        self._error = None
        if Pocket4State is None:
            self._error = "Pocket 4 ROS interfaces unavailable; source the sensor_hub overlay"
            if _INTERFACE_ERROR:
                self._error += ": " + _INTERFACE_ERROR
            return
        try:
            self._subscription = node.create_subscription(Pocket4State, self.topic, self._state_cb, 10)
        except Exception as exc:
            self._error = "Pocket 4 ROS interface initialization failed: " + str(exc)
        if SetPocket4View is not None:
            try:
                self._view_client = node.create_client(SetPocket4View, cfg.pocket4_view_service)
            except (RuntimeError, ValueError):
                pass  # Read-only observations can still work.

    def _state_cb(self, msg):
        record = {"receive_time_ns": time.monotonic_ns(), "stamp_ns": int(msg.header.stamp.sec) * 1000000000
                  + int(msg.header.stamp.nanosec), "connected": bool(msg.connected), "valid": bool(msg.valid),
                  "zoom_source": str(msg.zoom_source), "last_error": str(msg.last_error)}
        for name in ("pan_deg", "tilt_deg", "pan_min_deg", "pan_max_deg", "tilt_min_deg", "tilt_max_deg",
                     "zoom_ratio", "zoom_min_ratio", "zoom_max_ratio", "hfov_deg"):
            record[name] = _finite(getattr(msg, name))
        for name in VIEW_FIELDS.values():
            record[name] = bool(getattr(msg, name, False))
        with self._lock:
            self._record = record

    def state(self) -> dict:
        with self._lock:
            record = copy.deepcopy(self._record)
        result = {"sensor": "pocket4_state", "device": "dji_osmo_pocket_4", "ok": False, "connected": False,
                  "fresh": False, "age_ms": None, "pan_deg": None, "tilt_deg": None, "zoom_ratio": None,
                  "hfov_deg": None, "zoom_source": None, "range": None,
                  "writable": dict.fromkeys(VIEW_FIELDS, False)}
        if self._error:
            result["error"] = self._error
            return result
        if record is None:
            result["error"] = "No Pocket 4 state received"
            return result
        age = (time.monotonic_ns() - record["receive_time_ns"]) / 1e6
        result.update(age_ms=round(age, 1), connected=record["connected"], fresh=age <= self.freshness_ms,
                      zoom_source=record["zoom_source"], stamp_ns=record.get("stamp_ns"))
        result["ok"] = bool(result["fresh"] and record["connected"] and record["valid"])
        if result["ok"]:
            result.update({name: None if record[name] is None else round(record[name], 2)
                           for name in ("pan_deg", "tilt_deg", "zoom_ratio", "hfov_deg")})
            result["range"] = {"pan_deg": [record["pan_min_deg"], record["pan_max_deg"]],
                               "tilt_deg": [record["tilt_min_deg"], record["tilt_max_deg"]],
                               "zoom": [record["zoom_min_ratio"], record["zoom_max_ratio"]]}
            result["writable"] = {field: record[name] for field, name in VIEW_FIELDS.items()}
        elif not record["connected"]:
            result["error"] = record["last_error"] or "Pocket 4 is disconnected"
        elif not result["fresh"]:
            result["error"] = "Pocket 4 state is stale"
        else:
            result["error"] = record["last_error"] or "Pocket 4 state is invalid"
        return result

    def set_view(self, targets: dict) -> dict:
        if not valid_targets(targets):
            return {"ok": False, "error": "invalid_pocket4_targets"}
        state = self.state()
        client = self._view_client
        if not state["ok"] or client is None or not client.service_is_ready():
            return {"ok": False, "error": "pocket4_unavailable", "camera_state": state}
        unsupported = [field for field in targets
                       if not state["writable"][RELATIVE_VIEW_FIELDS.get(field, field)]]
        if unsupported:
            return {"ok": False, "error": "pocket4_axis_unavailable", "axes": unsupported,
                    "camera_state": state}

        resolved_targets = targets.copy()
        relative_context = {}
        relative_clamped = False
        for relative, absolute in RELATIVE_VIEW_FIELDS.items():
            if relative not in targets:
                continue
            axis = absolute.partition("_")[0]
            initial = state[absolute]
            lower, upper = state["range"][absolute]
            if initial is None or lower is None or upper is None or lower > upper:
                return {"ok": False, "error": f"pocket4_{axis}_state_unavailable", "camera_state": state}
            delta = float(targets[relative])
            relative_context.update({f"initial_{absolute}": initial, f"requested_{relative}": delta})
            target = initial + delta
            bounded = min(upper, max(lower, target))
            if (bounded < initial and delta >= 0) or (bounded > initial and delta <= 0):
                return {"ok": False, "error": f"pocket4_{axis}_limit", "camera_state": state, **relative_context}
            relative_clamped = relative_clamped or bounded != target
            resolved_targets[absolute] = bounded

        request = SetPocket4View.Request()
        for field in VIEW_FIELDS:
            setattr(request, field, float(resolved_targets.get(field, math.nan)))
        ready = threading.Event()
        try:
            future = client.call_async(request)
            future.add_done_callback(lambda _: ready.set())
            if not ready.wait(2.0):
                future.cancel()
                return {"ok": False, "error": "pocket4_receipt_timeout", "camera_state": self.state()}
            reply = future.result()
        except Exception:
            return {"ok": False, "error": "pocket4_service_failed", "camera_state": self.state()}
        return {"ok": bool(reply.success), "accepted": bool(reply.success), "message": reply.message,
                "targets_sent": {field: _finite(getattr(reply, field)) for field in VIEW_FIELDS},
                "clamped": relative_clamped or bool(reply.clamped), "camera_state": self.state(), **relative_context}

    def close(self):
        subscription, self._subscription = self._subscription, None
        if subscription is not None:
            try:
                self._node.destroy_subscription(subscription)
            except Exception:
                pass
        if self._view_client is not None:
            self._node.destroy_client(self._view_client)
            self._view_client = None
