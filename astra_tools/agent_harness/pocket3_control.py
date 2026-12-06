"""Pocket 3 camera state and calibrated view commands for the ROS bridge."""
from __future__ import annotations

from collections import deque
import copy
import math
import os
import threading
import time

from .pocket_view import RELATIVE_VIEW_FIELDS, finite_number as _finite, valid_targets

try:
    from sensor_hub_msgs.msg import Pocket3State
    _INTERFACE_ERROR = None
except Exception as exc:
    # A missing sensor_hub overlay must not disable existing phone observations.
    Pocket3State = None
    _INTERFACE_ERROR = str(exc)

try:
    from sensor_hub_msgs.srv import SetPocket3Control
except ImportError:
    SetPocket3Control = None


_UNITS = {"pan_deg": "deg", "tilt_deg": "deg", "zoom_raw": "native", "zoom_ratio": "x"}
_RATIO_SOURCE = "native_raw_div_100_user_confirmed"
_AXES = {"pan_deg": "pan", "tilt_deg": "tilt", "zoom_ratio": "zoom_raw"}
_RAW_TO_RAD = math.pi / (180.0 * 3600.0)
_SETTLE_WINDOW_NS = 180_000_000
_SETTLE_POLL_S = 0.03
_POSE_HISTORY_SIZE = 256
_POSE_MAX_SKEW_NS = 180_000_000
_POSE_STABLE_DEG = 0.5
_POSE_WAIT_S = 0.15


def _degrees(value):
    if value is None:
        return None
    result = _finite(math.degrees(value))
    # Normalize floating-point noise from the conversion of integer arcseconds.
    return None if result is None else round(result, 12)


def _navigation_mount_yaw():
    configured = os.getenv("POCKET3_NAV_MOUNT_YAW_DEG")
    try:
        return _finite(float(configured)) if configured is not None else None
    except ValueError:
        return None


class Pocket3Controller:
    def __init__(self, node, cfg):
        self.node = node
        self.topic = cfg.pocket3_state_topic
        self.freshness_ms = float(cfg.pocket3_state_freshness_ms)
        self._navigation_mount_yaw = _navigation_mount_yaw()
        self._calibration = {}
        for axis, default_sign in (("pan", -1), ("tilt", 1)):
            sign = _finite(getattr(cfg, f"pocket3_{axis}_sign", default_sign))
            zero = _finite(getattr(cfg, f"pocket3_{axis}_zero_deg", 0.0))
            if sign in (-1, 1) and zero is not None:
                self._calibration[axis + "_deg"] = (sign, zero)
        self._lock = threading.Lock()
        self._pose_changed = threading.Condition(self._lock)
        self._pose_history = deque(maxlen=_POSE_HISTORY_SIZE)
        self._record = None
        self._subscription = None
        self._view_client = None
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
            return
        if SetPocket3Control is not None:
            try:
                service = getattr(cfg, "pocket3_control_service", "/sensors/pocket3/set_control")
                self._view_client = node.create_client(SetPocket3Control, service)
            except (AttributeError, RuntimeError, ValueError):
                pass  # Read-only state is still available.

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
        with self._pose_changed:
            self._record = record
            self._record_pose(record)

    def _record_pose(self, record):
        stamp = record["stamp_ns"]
        if (not record.get("stamp_shape_valid") or stamp <= 0 or record.get("timestamp_source") != "host_receive"
                or not record.get("connected") or not record.get("valid")
                or not record.get("pan_valid") or not record.get("tilt_valid") or len(self._calibration) != 2):
            if self._pose_history:
                self._pose_history.clear()
                self._pose_changed.notify_all()
            return
        if self._pose_history:
            last_stamp = self._pose_history[-1][0]
            if stamp == last_stamp:
                return
            if stamp < last_stamp:
                self._pose_history.clear()
        pan = self._view_angle("pan_deg", _degrees(record["pan_rad"]))
        tilt = self._view_angle("tilt_deg", _degrees(record["tilt_rad"]))
        if pan is None or tilt is None:
            self._pose_history.clear()
        else:
            zoom = record["zoom_raw"] if record.get("zoom_valid") else None
            self._pose_history.append((stamp, pan, tilt, None if zoom is None else zoom / 100.0))
        self._pose_changed.notify_all()

    def gimbal_at(self, capture_stamp_ns):
        """Approximate the capture-time pose only across stable host-timestamped samples."""
        if type(capture_stamp_ns) is not int or capture_stamp_ns <= 0 or self._closed or self._error:
            return None
        deadline = time.monotonic() + _POSE_WAIT_S
        with self._pose_changed:
            while not self._pose_history or self._pose_history[-1][0] <= capture_stamp_ns:
                if self._closed or not 0 <= time.time_ns() - capture_stamp_ns <= _POSE_MAX_SKEW_NS:
                    return None
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._pose_changed.wait(remaining)
            after = self._pose_history[-1]
            for before in reversed(self._pose_history):
                if before[0] <= capture_stamp_ns:
                    break
                after = before
            else:
                return None
        before_ns, pan_before, tilt_before, zoom_before = before
        after_ns, pan_after, tilt_after, zoom_after = after
        if after_ns - before_ns > _POSE_MAX_SKEW_NS:
            return None
        pan_delta = math.remainder(pan_after - pan_before, 360.0)
        tilt_delta = tilt_after - tilt_before
        if max(abs(pan_delta), abs(tilt_delta)) > _POSE_STABLE_DEG:
            return None
        weight = (capture_stamp_ns - before_ns) / (after_ns - before_ns)
        return {"pan_deg": pan_before + weight * pan_delta, "tilt_deg": tilt_before + weight * tilt_delta,
                "zoom_ratio": zoom_before if zoom_before == zoom_after else None,
                "mount_yaw_deg": self._navigation_mount_yaw,
                "gimbal_sample_before_ns": before_ns, "gimbal_sample_after_ns": after_ns}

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
            "pan_rad": None, "tilt_rad": None, "pan_deg": None, "tilt_deg": None, "roll_rad": None, "roll_deg": None,
            "range": None, "writable": dict.fromkeys(_AXES, False),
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
        if result["ok"]:
            result["range"] = {"pan_deg": [None, None], "tilt_deg": [None, None],
                               "zoom": [ratio["minimum"], ratio["maximum"]]}
            for field in self._calibration:
                descriptor = result["controls"][field]
                result[field] = self._view_angle(field, descriptor["value"])
                limits = [self._view_angle(field, descriptor[bound]) for bound in ("minimum", "maximum")]
                if all(limit is not None for limit in limits):
                    result["range"][field] = sorted(limits)
                    result["writable"][field] = descriptor["writable"] and result[field] is not None
            result["writable"]["zoom_ratio"] = ratio["writable"]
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

    def _view_angle(self, field, native_degrees):
        if native_degrees is None:
            return None
        sign, zero = self._calibration[field]
        return _finite(round(sign * (native_degrees - zero), 12))

    def _command_value(self, field, value):
        if field == "zoom_ratio":
            return float(round(value * 100.0))
        sign, zero = self._calibration[field]
        # Match the sensor service's native arcsecond conversion at the range boundaries.
        return round((sign * value + zero) * 3600.0) * _RAW_TO_RAD

    def _reported_value(self, field, value):
        value = _finite(value)
        if field == "zoom_ratio":
            return None if value is None else value / 100.0
        return self._view_angle(field, _degrees(value))

    def set_view(self, targets):
        if not valid_targets(targets):
            return {"ok": False, "error": "invalid_pocket3_targets"}
        state = self.state()
        client = self._view_client
        if not state["ok"] or client is None or not client.service_is_ready():
            return {"ok": False, "error": "pocket3_unavailable", "camera_state": state}
        unsupported = [field for field in targets
                       if not state["writable"][RELATIVE_VIEW_FIELDS.get(field, field)]]
        if unsupported:
            return {"ok": False, "error": "pocket3_axis_unavailable", "axes": unsupported, "camera_state": state}

        axes = {}
        relative_context = {}
        for field, value in targets.items():
            value = float(value)
            absolute = RELATIVE_VIEW_FIELDS.get(field, field)
            target = value
            if field in RELATIVE_VIEW_FIELDS:
                initial = state[absolute]
                relative_context.update({f"initial_{absolute}": initial, f"requested_{field}": value})
                target += initial
            lower, upper = state["range"]["zoom" if absolute == "zoom_ratio" else absolute]
            bounded = min(upper, max(lower, target))
            if field in RELATIVE_VIEW_FIELDS and ((bounded < initial and value >= 0)
                                                  or (bounded > initial and value <= 0)):
                axis = _AXES[absolute]
                return {"ok": False, "error": f"pocket3_{axis}_limit", "camera_state": state, **relative_context}
            axes[absolute] = {"field": field, "requested_value": value, "requested_target": _finite(target),
                              "bounded_target": bounded, "clamped": bounded != target, "outcome": "not_sent",
                              "accepted": False, "accepted_target": None, "readback": None, "feedback_valid": False}

        # ROS exposes one control per request. Keep the total wait below the bridge RPC deadline.
        deadline = time.monotonic() + 3.5
        combined_angles = "pan_deg" in axes and "tilt_deg" in axes
        tilt_blocked = False
        for absolute in _AXES:
            if absolute not in axes:
                continue
            receipt = axes[absolute]
            if time.monotonic() >= deadline:
                break
            wait_for_pan = combined_angles and absolute == "pan_deg"
            if wait_for_pan:
                command_stamp = max(state["stamp_ns"], time.time_ns())
            self._send_axis(client, absolute, receipt, deadline)
            if receipt["outcome"] == "unknown":
                break
            if wait_for_pan and receipt["accepted"]:
                # UVC pan and tilt share a control. Writing tilt while pan moves can replace the pan target.
                settled = self._wait_for_axis_settle(absolute, receipt["accepted_target"], command_stamp, deadline)
                receipt.update(settled=settled is not None, settled_readback=settled)
                if settled is None:
                    tilt_blocked = True
                    axes["tilt_deg"]["message"] = "Pan did not settle near its accepted target within the command deadline"
                    break

        accepted = sum(receipt["accepted"] for receipt in axes.values())
        complete = accepted == len(axes)
        unknown = any(receipt["outcome"] == "unknown" for receipt in axes.values())
        result = {"ok": complete, "accepted": complete, "partial": 0 < accepted < len(axes),
                  "targets_sent": {field: axes[field]["accepted_target"] if field in axes else None for field in _AXES},
                  "clamped": any(receipt["clamped"] for receipt in axes.values()), "axes": axes,
                  "camera_state": self.state(), "command_outcome_unknown": unknown,
                  "physical_arrival_confirmed": False, **relative_context}
        if not complete:
            if tilt_blocked:
                result["error"] = "pocket3_pan_not_settled"
            else:
                result["error"] = "pocket3_command_outcome_unknown" if unknown else "pocket3_view_incomplete"
        return result

    def _wait_for_axis_settle(self, field, target, after_stamp, deadline):
        if target is None:
            return None
        last_stamp = after_stamp
        stable_since = None
        while time.monotonic() < deadline:
            state = self.state()
            stamp, actual = state["stamp_ns"], state[field]
            if not state["ok"] or actual is None:
                stable_since = None
            elif stamp > last_stamp:
                last_stamp = stamp
                step = state["controls"][field]["step"]
                tolerance = max(1.0, (step or 0.0) / 2)
                if abs(actual - target) > tolerance:
                    stable_since = None
                elif stable_since is None or max(stable_max, actual) - min(stable_min, actual) > tolerance:
                    stable_since = stamp
                    stable_min = stable_max = actual
                else:
                    stable_min, stable_max = min(stable_min, actual), max(stable_max, actual)
                    if stamp - stable_since >= _SETTLE_WINDOW_NS:
                        return actual
            time.sleep(min(_SETTLE_POLL_S, max(0.0, deadline - time.monotonic())))
        return None

    def _send_axis(self, client, field, receipt, deadline):
        request = SetPocket3Control.Request()
        request.control = _AXES[field]
        request.value = self._command_value(field, receipt["bounded_target"])
        ready = threading.Event()
        try:
            future = client.call_async(request)
            future.add_done_callback(lambda _: ready.set())
            if not ready.wait(max(0.0, deadline - time.monotonic())):
                raise TimeoutError("Pocket 3 control response timed out")
            reply = future.result()
            accepted = bool(reply.success)
            applied = self._reported_value(field, reply.applied_value) if accepted else None
            readback = self._reported_value(field, reply.current_value) if accepted and reply.feedback_valid else None
            receipt.update(accepted=accepted, outcome="accepted" if accepted else "rejected",
                           accepted_target=applied, readback=readback, feedback_valid=readback is not None,
                           message=str(reply.message))
        except Exception as exc:
            receipt.update(outcome="unknown", message=str(exc))

    @staticmethod
    def _valid_descriptor(descriptor):
        minimum, maximum, step = (descriptor[key] for key in ("minimum", "maximum", "step"))
        return minimum is not None and maximum is not None and step is not None and minimum <= maximum and step > 0

    def close(self):
        with self._pose_changed:
            self._closed = True
            self._pose_history.clear()
            self._pose_changed.notify_all()
        subscription, self._subscription = self._subscription, None
        if subscription is not None:
            try:
                self.node.destroy_subscription(subscription)
            except Exception:
                pass
        client, self._view_client = self._view_client, None
        if client is not None:
            try:
                self.node.destroy_client(client)
            except Exception:
                pass
