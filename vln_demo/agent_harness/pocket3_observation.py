"""Serialize camera-only aiming, state readback, and post-aim Pocket 3 images."""
from __future__ import annotations

import asyncio
import math
import time
import uuid


# A miss costs the model this long; while walking the gimbal often settles
# 8-11 deg off target, so the default tolerance allows that and still centres
# the target within about 1/8 of the 85 deg frame.
TOTAL_TIMEOUT_S = 6.0
STABLE_S = 0.5
POLL_S = 0.1
DEFAULT_ANGLE_TOLERANCE_DEG = 10.0
STABLE_READBACK_SPAN_DEG = 1.0
_AXES = ("pan_deg", "tilt_deg")
_STREAMS = {"low": "pocket3_image", "hd": "pocket3_image_hd"}


class _ObservationError(Exception):
    pass


class _ObservationTimeout(_ObservationError):
    pass


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return result if math.isfinite(result) else None


def _arguments(arguments):
    if not isinstance(arguments, dict) or set(arguments) != {"pan_deg", "tilt_deg", "resolution"}:
        raise _ObservationError("Exactly pan_deg, tilt_deg and resolution are required")
    if arguments["resolution"] not in ("low", "hd", "both"):
        raise _ObservationError("resolution must be low, hd or both")
    result = {"resolution": arguments["resolution"]}
    for axis in _AXES:
        value = _number(arguments[axis])
        if value is None:
            raise _ObservationError(axis + " must be a finite number, not a boolean or string")
        result[axis] = value
    return result


def _timestamp(value):
    # Preserve integer nanoseconds: float conversion loses ordering precision.
    return value if isinstance(value, int) and not isinstance(value, bool) and value > 0 else None


def _position(state):
    if not isinstance(state, dict):
        return None
    controls = state.get("controls") or {}
    return {**{axis: (controls.get(axis) or {}).get("value") for axis in _AXES},
            "roll_deg": state.get("roll_deg"), "zoom_ratio": state.get("zoom_ratio"),
            "zoom_raw": (controls.get("zoom_raw") or {}).get("value"),
            "angle_reference": state.get("angle_reference", "device_uncalibrated")}


def _brief_state(state):
    if not isinstance(state, dict):
        return {"ok": False, "error": "Invalid Pocket 3 state response"}
    keys = ("ok", "available", "connected", "valid", "fresh", "stamp_ns", "receive_time_ns",
            "timestamp_source", "timestamp_valid", "age_ms", "source_age_ms", "error")
    return {**{key: state[key] for key in keys if key in state}, "position": _position(state)}


def _brief_frame(frame):
    if not isinstance(frame, dict):
        return {"ok": False, "error": "Invalid Pocket 3 image response"}
    keys = ("ok", "fresh", "stamp_ns", "receive_time_ns", "age_ms", "source_age_ms", "width", "height",
            "jpeg_width", "jpeg_height", "topic", "sensor", "error")
    return {key: frame[key] for key in keys if key in frame}


def _brief_control(result, command):
    summary = {"control": command["control"], "requested_value": command["value"],
               "request_id": command["request_id"]}
    if not isinstance(result, dict):
        return {**summary, "ok": False, "error": "Invalid Pocket 3 control response"}
    keys = ("ok", "success", "outcome", "may_have_applied", "applied_value", "current_value",
            "feedback_valid", "physical_arrival_confirmed", "issued_at_unix_ns", "message", "error")
    summary.update({key: result[key] for key in keys if key in result})
    return summary


class Pocket3Observer:
    """One instance must be shared by all directed images and manual camera writes.

    The lock is public so the existing single-control MCP tool can share it.
    Readback confirms device-reported controls, not independently measured pose.
    ``request`` is an async bridge callback accepting ``timeout_ms``.
    """
    def __init__(self, *, clock=None, sleep=None):
        self.lock = asyncio.Lock()
        self._clock = time if clock is None else clock
        self._sleep = asyncio.sleep if sleep is None else sleep

    async def observe(self, arguments, request, control_timeout_ms=2500,
                      angle_tolerance_deg=DEFAULT_ANGLE_TOLERANCE_DEG):
        metadata = {"sensor": "pocket3_observation", "ok": False, "requested_position": None,
                    "stage": "validation", "failure_stage": None, "waiting_axis": None, "wait_reason": None,
                    "angle_error_deg": {axis: None for axis in _AXES}, "pending_streams": [],
                    "reported_position": None, "resolution": None, "control_results": [],
                    "applied_position": {}, "pending_axes": list(_AXES),
                    "state_before": None, "state_after": None, "issued_at_unix_ns": None,
                    "state_confirmed_at_unix_ns": None, "state_confirmed_monotonic_ns": None,
                    "settle_reset_count": 0, "confirmation": "state_readback",
                    "axis_confirmations": {}, "physical_arrival_confirmed": False, "images": {}}
        frames = {}
        try:
            target = _arguments(arguments)
            timeout = _number(control_timeout_ms)
            if timeout is None or not 0 < timeout <= 10000:
                raise _ObservationError("control_timeout_ms must be finite and in (0, 10000]")
            tolerance = _number(angle_tolerance_deg)
            if tolerance is None or tolerance <= 0:
                raise _ObservationError("angle_tolerance_deg must be a positive finite number")
        except _ObservationError as exc:
            metadata["failure_stage"] = metadata["stage"]
            metadata["error"] = str(exc)
            return metadata, frames
        metadata.update(resolution=target["resolution"], requested_position={axis: target[axis] for axis in _AXES})
        tolerances = {axis: tolerance for axis in _AXES}
        metadata["angle_tolerance_deg"] = tolerances
        metadata["target_readback_position"] = {axis: target[axis] for axis in _AXES}
        selected = list(_STREAMS) if target["resolution"] == "both" else [target["resolution"]]
        metadata["pending_streams"] = list(selected)
        deadline = self._clock.monotonic() + TOTAL_TIMEOUT_S
        acquired = False
        confirmed_mono_ns = None

        def phase(stage, axis=None):
            metadata.update(stage=stage, waiting_axis=axis, wait_reason=None)

        def remaining():
            value = deadline - self._clock.monotonic()
            if value <= 0:
                raise _ObservationTimeout("Pocket 3 observation deadline reached")
            return value

        async def call(payload, timeout_ms=1000):
            seconds = remaining()
            budget_ms = max(1, min(int(timeout_ms), int(seconds * 1000)))
            return await asyncio.wait_for(request(payload, timeout_ms=budget_ms),
                                          timeout=min(seconds, budget_ms / 1000.0))

        async def read_state():
            state = await call("pocket3_state")
            metadata["state_after"] = _brief_state(state)
            metadata["reported_position"] = _position(state)
            position = metadata["reported_position"] or {}
            metadata["angle_error_deg"] = {
                axis: abs(actual - target[axis]) if (actual := _number(position.get(axis))) is not None else None
                for axis in _AXES}
            return state

        def usable(state):
            if not isinstance(state, dict) or not all(state.get(key) for key in ("ok", "fresh", "connected")):
                return False
            stamp, received = _timestamp(state.get("stamp_ns")), _timestamp(state.get("receive_time_ns"))
            limit = _number(state.get("freshness_limit_ms", 1500))
            return (stamp is not None and received is not None and limit is not None and limit > 0
                    and 0 <= (self._clock.monotonic_ns() - received) / 1e6 <= limit
                    and -1000 <= (self._clock.time_ns() - stamp) / 1e6 <= limit)

        def matches(state, expected, tolerances):
            if not usable(state):
                return False
            controls = state.get("controls") or {}
            for axis in _AXES:
                actual = _number((controls.get(axis) or {}).get("value"))
                if actual is None or abs(actual - expected[axis]) > tolerances[axis] + 1e-7:
                    return False
            return True

        async def confirm_written_axis(axis, target_deg, tolerance_deg, issued_unix_ns, issued_monotonic_ns,
                                       before_deg):
            # Pan and tilt share a compound USB control. Let the first axis
            # reach its readback target before a later write preserves it.
            phase("confirm_pan" if axis == "pan_deg" else "confirm_tilt", axis)
            stable_since = None
            last_stamp = None
            samples = 0
            response_seen = False
            stable_min = stable_max = None
            while True:
                remaining()
                state = await read_state()
                stamp = _timestamp(state.get("stamp_ns")) if isinstance(state, dict) else None
                received = _timestamp(state.get("receive_time_ns")) if isinstance(state, dict) else None
                descriptor = (state.get("controls") or {}).get(axis) or {} if isinstance(state, dict) else {}
                actual = _number(descriptor.get("value"))
                if (usable(state) and stamp is not None and received is not None
                        and stamp > issued_unix_ns and received > issued_monotonic_ns
                        and actual is not None and abs(actual - target_deg) <= tolerance_deg + 1e-7):
                    # A wider target window can already contain the pre-command
                    # reading. Do not let that cached position authorize a second
                    # compound USB write before the first one has responded.
                    response_seen = response_seen or abs(actual - before_deg) >= 0.1 - 1e-7
                    if not response_seen:
                        metadata["wait_reason"] = "control_response"
                        await self._sleep(min(POLL_S, remaining()))
                        continue
                    metadata["wait_reason"] = "readback_stability"
                    if stable_since is None:
                        stable_since = self._clock.monotonic()
                        stable_min = stable_max = actual
                    elif max(stable_max, actual) - min(stable_min, actual) > STABLE_READBACK_SPAN_DEG + 1e-7:
                        stable_since = self._clock.monotonic()
                        stable_min = stable_max = actual
                        last_stamp, samples = None, 0
                    else:
                        stable_min, stable_max = min(stable_min, actual), max(stable_max, actual)
                    if last_stamp is None or stamp > last_stamp:
                        last_stamp, samples = stamp, samples + 1
                    if samples >= 2 and self._clock.monotonic() - stable_since >= STABLE_S:
                        metadata["axis_confirmations"][axis] = {
                            "target_deg": target_deg, "reported_deg": actual,
                            "error_deg": abs(actual - target_deg), "tolerance_deg": tolerance_deg,
                            "state_stamp_ns": stamp, "receive_time_ns": received,
                            "confirmed_at_unix_ns": self._clock.time_ns(), "confirmation": "state_readback"}
                        metadata["wait_reason"] = None
                        return
                else:
                    metadata["wait_reason"] = (
                        "angle_tolerance" if usable(state) and actual is not None
                        and stamp is not None and received is not None
                        and stamp > issued_unix_ns and received > issued_monotonic_ns
                        else "fresh_post_command_state")
                    stable_since, last_stamp, samples = None, None, 0
                    stable_min = stable_max = None
                await self._sleep(min(POLL_S, remaining()))

        def valid_frame(frame):
            if (metadata["state_confirmed_at_unix_ns"] is None or confirmed_mono_ns is None
                    or not isinstance(frame, dict) or not frame.get("ok")
                    or not frame.get("fresh") or not frame.get("jpeg_base64")):
                return False
            stamp, received = _timestamp(frame.get("stamp_ns")), _timestamp(frame.get("receive_time_ns"))
            limit = _number(frame.get("freshness_limit_ms", 2500))
            return (stamp is not None and received is not None and limit is not None and limit > 0
                    and stamp > metadata["state_confirmed_at_unix_ns"] and received > confirmed_mono_ns
                    and 0 <= (self._clock.monotonic_ns() - received) / 1e6 <= limit
                    and -1000 <= (self._clock.time_ns() - stamp) / 1e6 <= limit)

        try:
            phase("waiting_lock")
            try:
                await asyncio.wait_for(self.lock.acquire(), timeout=remaining())
            except asyncio.TimeoutError as exc:
                raise _ObservationTimeout("Pocket 3 camera is busy; timed out waiting for the observation lock") from exc
            acquired = True
            phase("initial_state")
            state = await read_state()
            metadata["state_before"] = _brief_state(state)
            metadata["state_after"] = None
            if not usable(state):
                raise _ObservationError("Pocket 3 state is unavailable or stale: " + str(state.get("error", "invalid state") if isinstance(state, dict) else "invalid response"))
            descriptors = state.get("controls") or {}
            command_skip_tolerances = {}
            phase("validate_targets")
            # Validate both axes before sending either write.
            for axis in _AXES:
                descriptor = descriptors.get(axis) or {}
                minimum, maximum, step = (_number(descriptor.get(key)) for key in ("minimum", "maximum", "step"))
                current = _number(descriptor.get("value"))
                if (not descriptor.get("writable") or None in (minimum, maximum, step, current)
                        or minimum > maximum or step <= 0):
                    raise _ObservationError(axis + " is not writable or has invalid reported controls")
                if not minimum <= target[axis] <= maximum:
                    raise _ObservationError(axis + " is outside the current device range; no controls were sent")
                # Command quantization decides whether a write is redundant;
                # the independent readback window must not suppress small aims.
                command_skip_tolerances[axis] = max(0.1, step / 2 + 1e-7)
            metadata["angle_reference"] = state.get("angle_reference", "device_uncalibrated")
            metadata["issued_at_unix_ns"] = self._clock.time_ns()
            issued_mono_ns = self._clock.monotonic_ns()
            latest_issue_ns = metadata["issued_at_unix_ns"]
            expected = {axis: target[axis] for axis in _AXES}
            applied_position = metadata["applied_position"]
            for axis in _AXES:
                if abs(descriptors[axis]["value"] - target[axis]) <= command_skip_tolerances[axis]:
                    applied_position[axis] = descriptors[axis]["value"]
                    metadata["pending_axes"].remove(axis)
                    continue
                phase("control_pan" if axis == "pan_deg" else "control_tilt", axis)
                before_deg = _number((metadata["reported_position"] or {}).get(axis))
                if before_deg is None:
                    before_deg = descriptors[axis]["value"]
                command = {"op": "pocket3_control", "control": axis, "value": target[axis],
                           "request_id": uuid.uuid4().hex}
                latest_issue_ns = self._clock.time_ns()
                issued_mono_ns = self._clock.monotonic_ns()
                try:
                    result = await call(command, timeout_ms=timeout)
                except Exception as exc:
                    metadata["control_results"].append({"control": axis, "requested_value": target[axis],
                                                        "request_id": command["request_id"], "outcome": "unknown",
                                                        "may_have_applied": True, "error": type(exc).__name__})
                    raise _ObservationError("Pocket 3 control outcome is unknown; read state before another command, do not automatically retry") from exc
                metadata["control_results"].append(_brief_control(result, command))
                if (not isinstance(result, dict) or not result.get("ok") or not result.get("success")
                        or result.get("outcome") == "unknown"):
                    raise _ObservationError("Pocket 3 control failed or has unknown outcome: " + str(result.get("error", result.get("message", "invalid response")) if isinstance(result, dict) else "invalid response"))
                applied = _number(result.get("applied_value"))
                applied_position[axis] = applied
                metadata["pending_axes"].remove(axis)
                if applied is not None:
                    if not descriptors[axis]["minimum"] <= applied <= descriptors[axis]["maximum"]:
                        raise _ObservationError("Pocket 3 control returned an applied value outside the reported device range")
                # Keep the window centered on the original request, so command
                # rounding cannot add another error allowance to the five degrees.
                await confirm_written_axis(axis, expected[axis], tolerances[axis], latest_issue_ns, issued_mono_ns,
                                           before_deg)
            phase("settle")
            stable_since = None
            last_stamp = None
            samples = 0

            def reset_settling(reason):
                nonlocal stable_since, last_stamp, samples, confirmed_mono_ns
                if stable_since is not None or metadata["state_confirmed_at_unix_ns"] is not None:
                    metadata["settle_reset_count"] += 1
                    metadata["last_settle_reset_reason"] = reason
                frames.clear()
                metadata["pending_streams"] = list(selected)
                phase("settle")
                for summary in metadata["images"].values():
                    summary.update(ok=False, post_aim_frame=False,
                                   error="Discarded because the reported direction left the target window")
                metadata["state_confirmed_at_unix_ns"] = None
                metadata["state_confirmed_monotonic_ns"] = None
                confirmed_mono_ns = None
                stable_since, last_stamp, samples = None, None, 0

            while True:
                remaining()
                state = await read_state()
                stamp = _timestamp(state.get("stamp_ns")) if isinstance(state, dict) else None
                received = _timestamp(state.get("receive_time_ns")) if isinstance(state, dict) else None
                post_request = (stamp is not None and received is not None
                                and stamp > latest_issue_ns and received > issued_mono_ns)
                if post_request and matches(state, expected, tolerances):
                    if stable_since is None:
                        stable_since = self._clock.monotonic()
                    if last_stamp is None or stamp > last_stamp:
                        samples += 1
                        last_stamp = stamp
                else:
                    reset_settling("Pocket 3 state was stale or outside the requested direction window")
                if (stable_since is None or samples < 2
                        or self._clock.monotonic() - stable_since < STABLE_S):
                    phase("settle")
                    await self._sleep(min(POLL_S, remaining()))
                    continue
                if metadata["state_confirmed_at_unix_ns"] is None:
                    metadata["state_confirmed_at_unix_ns"] = self._clock.time_ns()
                    confirmed_mono_ns = self._clock.monotonic_ns()
                    metadata["state_confirmed_monotonic_ns"] = confirmed_mono_ns
                phase("read_images")
                for name in selected:
                    frame = await call(_STREAMS[name])
                    accepted = valid_frame(frame)
                    summary = _brief_frame(frame)
                    summary.update(upstream_ok=bool(isinstance(frame, dict) and frame.get("ok")),
                                   ok=accepted, post_aim_frame=accepted)
                    if not accepted:
                        summary["error"] = summary.get("error") or "Image is missing, stale, or not newer than the confirmed camera state"
                    metadata["images"][name] = summary
                    if accepted:
                        frames[name] = frame
                    else:
                        frames.pop(name, None)
                metadata["pending_streams"] = [name for name in selected if name not in frames]
                if len(frames) == len(selected) and all(valid_frame(frame) for frame in frames.values()):
                    phase("verify_state")
                    final_state = await read_state()
                    if not matches(final_state, expected, tolerances):
                        reset_settling("Pocket 3 reported direction changed while obtaining images")
                    elif all(valid_frame(frame) for frame in frames.values()):
                        metadata["ok"] = True
                        phase("complete")
                        return metadata, frames
                await self._sleep(min(POLL_S, remaining()))
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            metadata["failure_stage"] = metadata["stage"]
            if isinstance(exc, (asyncio.TimeoutError, _ObservationTimeout)):
                metadata["error_code"] = "observation_timeout"
                stage = metadata["stage"]
                labels = {"waiting_lock": "等待相机锁", "initial_state": "读取初始状态",
                          "confirm_pan": "水平转向确认", "confirm_tilt": "俯仰转向确认",
                          "settle": "双轴稳定确认", "read_images": "等待转向后的新图",
                          "verify_state": "取图后的方向复核"}
                details = f"Pocket 3 timed out during {stage} ({labels.get(stage, stage)})"
                axis = metadata["waiting_axis"]
                if axis is not None:
                    position = metadata["reported_position"] or {}
                    details += (f"; {axis} target={target[axis]}, reported={position.get(axis)}, "
                                f"error={metadata['angle_error_deg'][axis]}, tolerance={tolerances[axis]} deg")
                if metadata["pending_axes"]:
                    details += "; controls not yet sent=" + ",".join(metadata["pending_axes"])
                if stage == "read_images":
                    details += "; pending_streams=" + ",".join(metadata["pending_streams"])
                if metadata["wait_reason"]:
                    details += "; waiting_for=" + metadata["wait_reason"]
                metadata["error"] = details
            else:
                metadata["error"] = str(exc) or type(exc).__name__
            if acquired and metadata["control_results"] and deadline > self._clock.monotonic():
                try:
                    await read_state()
                except Exception:
                    pass
            if metadata["state_confirmed_at_unix_ns"] is None:
                frames.clear()
            else:
                frames = {name: frame for name, frame in frames.items() if valid_frame(frame)}
            metadata["pending_streams"] = [name for name in selected if name not in frames]
            return metadata, frames
        finally:
            metadata["finished_at_unix_ns"] = self._clock.time_ns()
            if acquired:
                self.lock.release()
