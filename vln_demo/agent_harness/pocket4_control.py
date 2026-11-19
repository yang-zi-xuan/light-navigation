"""DJI Osmo Pocket 4 gimbal state and view control for the tool bridge.

Independent of the Pocket 3 controller. Angles use the robot-facing convention
of sensor_hub's Pocket4State: pan > 0 looks to the robot's left, tilt > 0 looks
up, 0/0 is the installed forward direction. A view change waits for the gimbal
readback to reach the target (or a timeout) so the caller can then read an
image that was taken after the move. No robot motion publisher is created.
"""
from __future__ import annotations

import copy
import math
import threading
import time

try:
    from sensor_hub_msgs.msg import Pocket4State
    from sensor_hub_msgs.srv import SetPocket4View
    _INTERFACE_ERROR = None
except Exception as exc:  # A missing overlay must not disable other sensors.
    Pocket4State = SetPocket4View = None
    _INTERFACE_ERROR = str(exc)


ANGLE_TOLERANCE_DEG = 10.0
ZOOM_TOLERANCE = 0.05
_FIELDS = {"pan_deg", "tilt_deg", "zoom", "relative", "request_id", "settle_timeout_s"}


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def validate_view_request(payload) -> dict:
    """At least one of pan_deg, tilt_deg, zoom; relative moves add to the current view."""
    if not isinstance(payload, dict):
        raise ValueError("view request must be an object")
    unknown = set(payload) - _FIELDS
    if unknown:
        raise ValueError("unknown view fields: " + ", ".join(sorted(map(str, unknown))))
    result = {"relative": bool(payload.get("relative", False))}
    if "relative" in payload and not isinstance(payload["relative"], bool):
        raise ValueError("relative must be a boolean")
    for name in ("pan_deg", "tilt_deg", "zoom"):
        if name in payload and payload[name] is not None:
            value = _finite(payload[name])
            if value is None:
                raise ValueError("%s must be a finite number" % name)
            result[name] = value
    if not any(name in result for name in ("pan_deg", "tilt_deg", "zoom")):
        raise ValueError("set at least one of pan_deg, tilt_deg, zoom")
    if "zoom" in result and result["zoom"] <= 0:
        raise ValueError("zoom must be positive")
    timeout = payload.get("settle_timeout_s", 3.0)
    if _finite(timeout) is None or not 0 <= timeout <= 10:
        raise ValueError("settle_timeout_s must be in [0, 10]")
    result["settle_timeout_s"] = float(timeout)
    return result


def resolve_targets(request: dict, state: dict) -> dict:
    """Absolute targets; relative pan/tilt add degrees and relative zoom multiplies."""
    targets = {}
    for axis, field in (("pan_deg", "pan_deg"), ("tilt_deg", "tilt_deg")):
        if axis in request:
            targets[axis] = request[axis] + (state[field] if request["relative"] else 0.0)
    if "zoom" in request:
        targets["zoom_ratio"] = request["zoom"] * (state["zoom_ratio"] if request["relative"] else 1.0)
    return targets


def arrived(targets: dict, state: dict) -> bool:
    for name, tolerance in (("pan_deg", ANGLE_TOLERANCE_DEG), ("tilt_deg", ANGLE_TOLERANCE_DEG),
                            ("zoom_ratio", ZOOM_TOLERANCE)):
        if name in targets and (state.get(name) is None or abs(state[name] - targets[name]) > tolerance):
            return False
    return True


class Pocket4Controller:
    def __init__(self, node, cfg):
        self.topic = cfg.pocket4_state_topic
        self.service = cfg.pocket4_view_service
        self.freshness_ms = float(cfg.pocket4_state_freshness_ms)
        self.timeout_ms = float(cfg.pocket4_view_timeout_ms)
        self._node = node
        self._lock = threading.Lock()
        self._updated = threading.Condition(self._lock)
        self._record = None
        self._subscription = self._client = None
        self._error = None
        if Pocket4State is None or SetPocket4View is None:
            self._error = "Pocket 4 ROS interfaces unavailable; source the sensor_hub overlay"
            if _INTERFACE_ERROR:
                self._error += ": " + _INTERFACE_ERROR
            return
        try:
            self._subscription = node.create_subscription(Pocket4State, self.topic, self._state_cb, 10)
            self._client = node.create_client(SetPocket4View, self.service)
        except Exception as exc:
            self._error = "Pocket 4 ROS interface initialization failed: " + str(exc)

    def _state_cb(self, msg):
        record = {"receive_time_ns": time.monotonic_ns(), "stamp_ns": int(msg.header.stamp.sec) * 1000000000
                  + int(msg.header.stamp.nanosec), "connected": bool(msg.connected), "valid": bool(msg.valid),
                  "zoom_source": str(msg.zoom_source), "last_error": str(msg.last_error)}
        for name in ("pan_deg", "tilt_deg", "pan_min_deg", "pan_max_deg", "tilt_min_deg", "tilt_max_deg",
                     "zoom_ratio", "zoom_min_ratio", "zoom_max_ratio", "hfov_deg"):
            record[name] = _finite(getattr(msg, name))
        for name in ("pan_writable", "tilt_writable", "zoom_writable"):
            record[name] = bool(getattr(msg, name))
        with self._updated:
            self._record = record
            self._updated.notify_all()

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

    def set_view(self, payload) -> dict:
        result = {"sensor": "pocket4_view", "ok": False, "accepted": False, "arrived": False, "outcome": "not_sent"}
        try:
            request = validate_view_request(payload)
        except ValueError as exc:
            return {**result, "error": str(exc)}
        if "request_id" in payload:
            result["request_id"] = payload["request_id"]
        state = self.state()
        if not state["ok"]:
            return {**result, "error": state.get("error", "Pocket 4 state is unavailable"), "state": state}
        targets = resolve_targets(request, state)
        if self._client is None or not self._client.service_is_ready():
            return {**result, "error": "Pocket 4 view service is unavailable", "state": state}
        ros_request = SetPocket4View.Request()
        ros_request.pan_deg = targets.get("pan_deg", math.nan)
        ros_request.tilt_deg = targets.get("tilt_deg", math.nan)
        ros_request.zoom_ratio = targets.get("zoom_ratio", math.nan)
        issued = time.time_ns()
        try:
            done = threading.Event()
            future = self._client.call_async(ros_request)
            future.add_done_callback(lambda _: done.set())
            if not done.wait(self.timeout_ms / 1000.0):
                raise TimeoutError("Pocket 4 view service response timed out")
            response = future.result()
        except Exception as exc:
            return {**result, "outcome": "unknown", "may_have_applied": True,
                    "error": str(exc) + "; read robot_observe pocket4 before another command"}
        sent = {name: round(value, 2) for name, value in (
            ("pan_deg", response.pan_deg), ("tilt_deg", response.tilt_deg), ("zoom_ratio", response.zoom_ratio))
            if math.isfinite(value)}
        result.update(accepted=bool(response.success), outcome="accepted" if response.success else "rejected",
                      target=sent, clamped=bool(response.clamped), message=str(response.message),
                      issued_at_unix_ns=issued)
        if not response.success:
            result["error"] = str(response.message) or "Pocket 4 rejected the view"
            return result
        deadline = time.monotonic() + request["settle_timeout_s"]
        state = self.state()
        while not arrived(sent, state) and time.monotonic() < deadline:
            with self._updated:
                self._updated.wait(timeout=min(0.2, max(0.0, deadline - time.monotonic())))
            state = self.state()
        result.update(ok=True, arrived=arrived(sent, state) and state["ok"], state=state,
                      settled_at_unix_ns=time.time_ns())
        if not result["arrived"]:
            result["unreached"] = [name for name in sent if not arrived({name: sent[name]}, state)]
            result["warning"] = ("camera accepted the target but these axes did not reach it: "
                                 + ", ".join(result["unreached"]))
        return result

    def close(self):
        for attribute, destroy in (("_subscription", "destroy_subscription"), ("_client", "destroy_client")):
            resource = getattr(self, attribute, None)
            if resource is not None:
                try:
                    getattr(self._node, destroy)(resource)
                except Exception:
                    pass
                setattr(self, attribute, None)
