"""Read-only Pocket 3 camera state for the ROS bridge."""
from __future__ import annotations

import copy
import math
import threading
import time

try:
    from sensor_hub_msgs.msg import Pocket3State
    _INTERFACE_ERROR = None
except Exception as exc:
    # A missing sensor_hub overlay must not disable existing phone observations.
    Pocket3State = None
    _INTERFACE_ERROR = str(exc)


_UNITS = {"pan_deg": "deg", "tilt_deg": "deg", "zoom_raw": "native", "zoom_ratio": "x"}
_RATIO_SOURCE = "native_raw_div_100_user_confirmed"


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        result = float(value)
    except (ValueError, TypeError, OverflowError):
        return None
    return result if math.isfinite(result) else None


def _degrees(value):
    if value is None:
        return None
    result = _finite(math.degrees(value))
    # Normalize floating-point noise from the conversion of integer arcseconds.
    return None if result is None else round(result, 12)


class Pocket3Controller:
    def __init__(self, node, cfg):
        self.node = node
        self.topic = cfg.pocket3_state_topic
        self.freshness_ms = float(cfg.pocket3_state_freshness_ms)
        self._lock = threading.Lock()
        self._record = None
        self._subscription = None
        self._closed = False
        self._error = None
        if not math.isfinite(self.freshness_ms) or self.freshness_ms <= 0:
            self._error = "POCKET3_STATE_FRESHNESS_MS must be finite and positive"
        elif Pocket3State is None:
            self._error = "Pocket 3 ROS interfaces unavailable; source the sensor_hub overlay"
            if _INTERFACE_ERROR:
                self._error += ": " + _INTERFACE_ERROR
        if self._error:
            return
        try:
            self._subscription = node.create_subscription(Pocket3State, self.topic, self._state_cb, 10)
        except Exception as exc:
            self._error = "Pocket 3 ROS interface initialization failed: " + str(exc)
            self.close()

    def _state_cb(self, msg):
        received = time.monotonic_ns()
        try:
            stamp = msg.header.stamp
            sec, nanosec = int(stamp.sec), int(stamp.nanosec)
            record = {
                "receive_time_ns": received,
                "header": {"frame_id": str(msg.header.frame_id),
                           "stamp": {"sec": sec, "nanosec": nanosec}},
                "stamp_ns": sec * 1000000000 + nanosec,
                "stamp_shape_valid": sec >= 0 and 0 <= nanosec < 1000000000,
                "angle_reference": str(msg.angle_reference),
                "timestamp_source": str(msg.timestamp_source),
                "last_error": str(msg.last_error),
            }
            for name in ("connected", "valid", "pan_valid", "tilt_valid", "roll_valid", "zoom_valid",
                         "zoom_ratio_valid", "pan_writable", "tilt_writable", "zoom_writable"):
                record[name] = bool(getattr(msg, name))
            for name in ("pan_rad", "tilt_rad", "roll_rad", "zoom_raw", "pan_raw", "tilt_raw",
                         "pan_min_rad", "pan_max_rad", "pan_step_rad", "tilt_min_rad", "tilt_max_rad",
                         "tilt_step_rad", "zoom_min_raw", "zoom_max_raw", "zoom_step_raw"):
                record[name] = _finite(getattr(msg, name))
        except Exception as exc:
            # A malformed new sample invalidates the cache rather than extending an old one.
            record = {"receive_time_ns": received, "stamp_ns": 0,
                      "error": "Invalid Pocket 3 state message: " + str(exc)}
        with self._lock:
            self._record = record

    def state(self) -> dict:
        with self._lock:
            record = copy.deepcopy(self._record)
        result = {
            "sensor": "pocket3_state", "device": "dji_osmo_pocket_3", "topic": self.topic,
            "available": record is not None, "connected": False,
            "valid": False, "fresh": False, "ok": False, "timestamp_valid": False,
            "freshness_limit_ms": self.freshness_ms if math.isfinite(self.freshness_ms) else None,
            "age_ms": None, "source_age_ms": None, "header": None, "stamp_ns": None,
            "angle_reference": "device_uncalibrated", "timestamp_source": "host_receive",
            "pan_rad": None, "tilt_rad": None, "roll_rad": None, "roll_deg": None,
            "roll_valid": False, "zoom_ratio": None, "zoom_ratio_valid": False,
            "device_zoom_ratio_valid": False, "zoom_ratio_source": _RATIO_SOURCE,
            "zoom_ratio_calibrated": False,
            "controls": {name: {"value": None, "minimum": None, "maximum": None,
                                "step": None, "unit": unit, "writable": False}
                         for name, unit in _UNITS.items()},
        }
        if self._error or self._closed:
            result["error"] = self._error or "Pocket 3 state subscriber is closed"
            return result
        if record is None:
            result["error"] = "No Pocket 3 state received"
            return result
        result.update({name: record[name] for name in ("header", "stamp_ns", "angle_reference", "timestamp_source")
                       if name in record})
        result["receive_time_ns"] = record["receive_time_ns"]
        result["age_ms"] = max(0.0, (time.monotonic_ns() - record["receive_time_ns"]) / 1e6)
        stamp = record["stamp_ns"]
        delta = (time.time_ns() - stamp) / 1e6 if stamp > 0 else None
        result["source_age_ms"] = None if delta is None else max(0.0, delta)
        result["timestamp_valid"] = bool(record.get("stamp_shape_valid") and delta is not None and delta >= -1000)
        result["fresh"] = bool("error" not in record and result["timestamp_valid"]
                               and result["age_ms"] <= self.freshness_ms
                               and result["source_age_ms"] <= self.freshness_ms)
        connected = result["connected"] = bool(record.get("connected"))
        usable = connected and result["fresh"]
        valid_axes = {}
        for name, field in (("pan", "pan_rad"), ("tilt", "tilt_rad"), ("zoom", "zoom_raw")):
            number = record.get(field)
            valid_axes[name] = bool(usable and record.get(name + "_valid") and number is not None
                                    and (number.is_integer() if name == "zoom" else _degrees(number) is not None))
            result[name + "_valid"] = valid_axes[name]
        result["valid"] = result["ok"] = bool(record.get("valid") and all(valid_axes.values()))
        for axis in ("pan", "tilt"):
            descriptor = result["controls"][axis + "_deg"]
            for target, source in (("minimum", "min"), ("maximum", "max"), ("step", "step")):
                number = record.get(axis + "_" + source + "_rad")
                descriptor[target] = _degrees(number)
            if valid_axes[axis]:
                result[axis + "_rad"] = record[axis + "_rad"]
                descriptor["value"] = _degrees(record[axis + "_rad"])
            descriptor["writable"] = bool(result["ok"] and record.get(axis + "_writable")
                                           and self._valid_descriptor(descriptor))
        zoom = result["controls"]["zoom_raw"]
        for target, source in (("minimum", "min"), ("maximum", "max"), ("step", "step")):
            number = record.get("zoom_" + source + "_raw")
            zoom[target] = int(number) if number is not None and number.is_integer() else None
        if valid_axes["zoom"]:
            zoom["value"] = int(record["zoom_raw"])
        zoom["writable"] = bool(result["ok"] and record.get("zoom_writable") and self._valid_descriptor(zoom))
        ratio = result["controls"]["zoom_ratio"]
        for name in ("value", "minimum", "maximum", "step"):
            ratio[name] = None if zoom[name] is None else zoom[name] / 100.0
        ratio["writable"] = zoom["writable"]
        result["zoom_ratio"] = ratio["value"]
        result["zoom_ratio_valid"] = valid_axes["zoom"]
        result["device_zoom_ratio_valid"] = bool(record.get("zoom_ratio_valid"))
        result["roll_valid"] = bool(usable and record.get("roll_valid") and _degrees(record.get("roll_rad")) is not None)
        if result["roll_valid"]:
            result["roll_rad"] = record["roll_rad"]
            result["roll_deg"] = _degrees(record["roll_rad"])
        if record.get("error"):
            result["error"] = record["error"]
        elif not result["timestamp_valid"]:
            result["error"] = "Invalid Pocket 3 state timestamp"
        elif not result["fresh"]:
            result["error"] = "Pocket 3 state is stale"
        elif not connected:
            result["error"] = "Pocket 3 is disconnected"
        elif not result["valid"]:
            result["error"] = record.get("last_error") or "Pocket 3 state is invalid"
        if record.get("last_error"):
            result["last_error"] = record["last_error"]
        return result

    @staticmethod
    def _valid_descriptor(descriptor):
        minimum, maximum, step = (descriptor[key] for key in ("minimum", "maximum", "step"))
        return minimum is not None and maximum is not None and step is not None and minimum <= maximum and step > 0

    def close(self):
        self._closed = True
        subscription, self._subscription = self._subscription, None
        if subscription is not None:
            try:
                self.node.destroy_subscription(subscription)
            except Exception:
                pass
