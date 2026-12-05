"""Read-only Pocket 4 gimbal state for the ROS bridge.

Positive pan looks left, positive tilt looks up, and zero is the installed
forward direction.
"""
from __future__ import annotations

import copy
import math
import threading
import time

try:
    from sensor_hub_msgs.msg import Pocket4State
    _INTERFACE_ERROR = None
except Exception as exc:  # A missing overlay must not disable other sensors.
    Pocket4State = None
    _INTERFACE_ERROR = str(exc)


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


class Pocket4Controller:
    def __init__(self, node, cfg):
        self.topic = cfg.pocket4_state_topic
        self.freshness_ms = float(cfg.pocket4_state_freshness_ms)
        self._node = node
        self._lock = threading.Lock()
        self._record = None
        self._subscription = None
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

    def _state_cb(self, msg):
        record = {"receive_time_ns": time.monotonic_ns(), "stamp_ns": int(msg.header.stamp.sec) * 1000000000
                  + int(msg.header.stamp.nanosec), "connected": bool(msg.connected), "valid": bool(msg.valid),
                  "zoom_source": str(msg.zoom_source), "last_error": str(msg.last_error)}
        for name in ("pan_deg", "tilt_deg", "pan_min_deg", "pan_max_deg", "tilt_min_deg", "tilt_max_deg",
                     "zoom_ratio", "zoom_min_ratio", "zoom_max_ratio", "hfov_deg"):
            record[name] = _finite(getattr(msg, name))
        with self._lock:
            self._record = record

    def state(self) -> dict:
        with self._lock:
            record = copy.deepcopy(self._record)
        result = {"sensor": "pocket4_state", "device": "dji_osmo_pocket_4", "ok": False, "connected": False,
                  "fresh": False, "age_ms": None, "pan_deg": None, "tilt_deg": None, "zoom_ratio": None,
                  "hfov_deg": None, "zoom_source": None, "range": None}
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
        elif not record["connected"]:
            result["error"] = record["last_error"] or "Pocket 4 is disconnected"
        elif not result["fresh"]:
            result["error"] = "Pocket 4 state is stale"
        else:
            result["error"] = record["last_error"] or "Pocket 4 state is invalid"
        return result

    def close(self):
        subscription, self._subscription = self._subscription, None
        if subscription is not None:
            try:
                self._node.destroy_subscription(subscription)
            except Exception:
                pass
