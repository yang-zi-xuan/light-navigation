"""Pocket 3 state and camera-only controls, shared by the MCP and ROS bridge.

The bridge calls ``set_control`` outside the ROS executor thread. The existing
executor delivers state and service responses; this component starts no thread
and never creates a robot motion publisher. Pure validation is usable without ROS.
"""
from __future__ import annotations

import copy
import math
import threading
import time

try:
    from sensor_hub_msgs.msg import Pocket3State
    from sensor_hub_msgs.srv import SetPocket3Control
    _INTERFACE_ERROR = None
except Exception as exc:
    # A missing sensor_hub overlay must not disable existing phone observations.
    Pocket3State = SetPocket3Control = None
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
    # ROS converts integer arcseconds to radians; remove floating conversion
    # noise so an exact advertised boundary remains a valid degree target.
    return None if result is None else round(result, 12)


def validate_control_request(payload) -> dict:
    """Validate an explicit, single camera control; never clamp or infer units."""
    if not isinstance(payload, dict):
        raise ValueError("Camera control must be an object")
    unknown = set(payload) - {"control", "value", "request_id"}
    if unknown:
        raise ValueError("Unknown camera control fields: " + ", ".join(sorted(map(str, unknown))))
    control = payload.get("control")
    if not isinstance(control, str) or control not in _UNITS:
        raise ValueError("control must be pan_deg, tilt_deg, zoom_raw, or zoom_ratio")
    value = _finite(payload.get("value"))
    if value is None:
        raise ValueError("value must be a finite number, not a boolean or string")
    if control == "zoom_raw" and not value.is_integer():
        raise ValueError("zoom_raw must be an integer in the reported native range")
    result = {"control": control, "value": int(value) if control == "zoom_raw" else value}
    if "request_id" in payload:
        request_id = payload["request_id"]
        if not isinstance(request_id, str) or not request_id.strip() or len(request_id) > 128:
            raise ValueError("request_id must be a nonempty string of at most 128 characters")
        result["request_id"] = request_id
    return result


class Pocket3Controller:
    def __init__(self, node, cfg):
        self.node = node
        self.topic = cfg.pocket3_state_topic
        self.service = cfg.pocket3_control_service
        self.freshness_ms = float(cfg.pocket3_state_freshness_ms)
        self.timeout_ms = float(cfg.pocket3_control_timeout_ms)
        self._lock = threading.Lock()
        self._record = None
        self._subscription = self._client = None
        self._closed = False
        self._error = None
        if not math.isfinite(self.freshness_ms) or self.freshness_ms <= 0:
            self._error = "POCKET3_STATE_FRESHNESS_MS must be finite and positive"
        elif not math.isfinite(self.timeout_ms) or not 0 < self.timeout_ms <= 10000:
            self._error = "POCKET3_CONTROL_TIMEOUT_MS must be finite and in (0, 10000]"
        elif Pocket3State is None or SetPocket3Control is None:
            self._error = "Pocket 3 ROS interfaces unavailable; source the sensor_hub overlay"
            if _INTERFACE_ERROR:
                self._error += ": " + _INTERFACE_ERROR
        if self._error:
            return
        try:
            self._subscription = node.create_subscription(Pocket3State, self.topic, self._state_cb, 10)
            self._client = node.create_client(SetPocket3Control, self.service)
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
            "service": self.service, "available": record is not None, "connected": False,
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
            result["error"] = self._error or "Pocket 3 control bridge is closed"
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

    def _control_result(self, request=None):
        request = request or {}
        control = request.get("control")
        result = {"sensor": "pocket3_control", "service": self.service, "ok": False, "success": False,
                  "control": control, "unit": _UNITS.get(control), "requested_value": request.get("value"),
                  "applied_value": None, "current_value": None, "feedback_valid": False,
                  "physical_arrival_confirmed": False, "may_have_applied": False, "outcome": "not_sent"}
        if "request_id" in request:
            result["request_id"] = request["request_id"]
        return result

    def set_control(self, payload) -> dict:
        try:
            request = validate_control_request(payload)
        except ValueError as exc:
            result = self._control_result()
            result.update(error=str(exc), message=str(exc))
            return result
        result = self._control_result(request)
        state = self.state()
        if not state["ok"]:
            error = state.get("error", "Pocket 3 state is unavailable")
        else:
            descriptor = state["controls"][request["control"]]
            if not descriptor["writable"]:
                error = "Requested Pocket 3 control is not writable or has an invalid native range"
            elif not descriptor["minimum"] <= request["value"] <= descriptor["maximum"]:
                error = "Requested value is outside the current native device range; no clamping applied"
            else:
                error = None
        if error:
            result.update(error=error, message=error)
            return result
        try:
            if self._client is None or not self._client.service_is_ready():
                raise RuntimeError("Pocket 3 control service is unavailable")
            ros_request = SetPocket3Control.Request()
            name, value = request["control"], request["value"]
            ros_request.control = {"pan_deg": "pan", "tilt_deg": "tilt"}.get(name, "zoom_raw")
            if name in ("pan_deg", "tilt_deg"):
                native_value = math.radians(value)
            elif name == "zoom_ratio":
                # Range validation above precedes quantization, so an out-of-range
                # ratio cannot round back into the native range and be accepted.
                native_value = float(round(value * 100.0))
            else:
                native_value = float(value)
            ros_request.value = native_value
        except Exception as exc:
            result.update(error=str(exc), message=str(exc))
            return result
        result["issued_at_unix_ns"] = time.time_ns()
        result["requested_native_value"] = native_value
        result["native_control"] = ros_request.control
        try:
            completed = threading.Event()
            future = self._client.call_async(ros_request)
            future.add_done_callback(lambda finished: completed.set())
            if not completed.wait(self.timeout_ms / 1000.0) and not future.done():
                raise TimeoutError("Pocket 3 service response timed out")
            response = future.result()
            if response is None:
                raise RuntimeError("Pocket 3 service returned no response")
        except Exception as exc:
            # Cancelling/retrying cannot establish whether a USB write happened.
            error = str(exc) + "; outcome unknown, read current state before another command; do not automatically retry"
            result.update(outcome="unknown", may_have_applied=True, error=error, message=error)
            return result
        success = bool(response.success)
        applied = _finite(response.applied_value) if success else None
        current = _finite(response.current_value) if success and response.feedback_valid else None
        result["applied_native_value"] = applied
        result["current_native_value"] = current
        if request["control"] in ("pan_deg", "tilt_deg"):
            applied = _degrees(applied)
            current = _degrees(current)
        elif request["control"] == "zoom_ratio":
            applied = None if applied is None else applied / 100.0
            current = None if current is None else current / 100.0
        result.update(ok=success, success=success, outcome="accepted" if success else "rejected",
                      may_have_applied=success, applied_value=applied, current_value=current,
                      feedback_valid=bool(success and response.feedback_valid and current is not None),
                      message=str(response.message))
        if not success:
            result["error"] = str(response.message) or "Pocket 3 USB command was rejected"
        return result

    def close(self):
        self._closed = True
        for attribute, destroy in (("_subscription", "destroy_subscription"), ("_client", "destroy_client")):
            resource = getattr(self, attribute, None)
            if resource is not None:
                try:
                    getattr(self.node, destroy)(resource)
                except Exception:
                    pass
                setattr(self, attribute, None)
