"""Codex owns decisions; this process only observes, binds and dispatches tools.

Optional bounded status waits observe already submitted requests.
All RPCs use one-shot sockets in worker threads. Motion receipts are persisted by
the CLI before dispatch and never retried implicitly.
"""
from __future__ import annotations

import asyncio
import copy
import hashlib
import json
import math
import os
import time
import uuid
from collections import deque
from types import SimpleNamespace

from .arm_control import valid_arm_step
from .arm_submission import ARM_ACTIONS, COMPLETION_TIMEOUT_S
from .codex_tools import ACTIVE_CONTROLLER, ACTIVE_POCKET_CAMERA, ARM_DEFAULT_SPEED_M_S, catalogue, validate
from .motion_plan import MovePlanError, plan_move
from .robot_controller import CONTROLLERS, active_end_effector, active_selection, arm_enabled
from .decision_journal import DecisionJournal, safe_emit
from .sonic_outlet import hand_target, spatial_hand_target, request as sonic_transport
from .spatial_waypoint import read_spatial_target


# robot_arm_move waits for the arm this long at most, well inside the client's tool
# timeout; a longer move returns status=executing and robot_query follows it.
ARM_MODE_RPC_MS = 15000
_ARM_RPY_FIELDS = ("roll_deg", "pitch_deg", "yaw_deg")
_SONIC_OBSERVATION_FIELDS = ("feedback", "tracking_comparison", "position_residual_m",
                             "feedback_sample_relation", "since_submission_s", "position_reference_limited")
_PALM_SAMPLE_MAX_GAP_S = .5


def _degrees(radians):
    return [round(math.degrees(float(value)), 3) for value in radians]


def _hand_poses(model, q):
    from .arm_kinematics import matrix_rpy
    poses = {}
    for side in ("left", "right"):
        hand = model.arm(q, side)
        pose = dict(zip("xyz", (round(float(v), 3) for v in hand["tool"])))
        pose.update(zip(_ARM_RPY_FIELDS, _degrees(matrix_rpy(hand["rotation"]))))
        poses[side] = pose
    return poses


def failure(error, **extra):
    return {"ok": False, "accepted": False, "error": error, **extra}


def transport(payload, timeout_ms=4500):
    import zmq
    sock = zmq.Context.instance().socket(zmq.REQ)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.SNDTIMEO, 250)
    sock.setsockopt(zmq.RCVTIMEO, timeout_ms)
    sock.connect(os.getenv("VLN_SENSOR_BRIDGE_ENDPOINT", "ipc:///tmp/longan_codex_bridge.sock"))
    try:
        sock.send_string(payload if isinstance(payload, str) else json.dumps(payload, allow_nan=False))
        reply = json.loads(sock.recv_string())
        return reply if isinstance(reply, dict) else failure("invalid_bridge_reply")
    except zmq.Again:
        return failure("bridge_unavailable", transport_unknown=True)
    finally:
        sock.close(0)


def _joint_sample_tick(feedback):
    tick = (feedback or {}).get("feedback_sample_tick")
    return tick if type(tick) is int and 0 <= tick < 2**32 else None


def compact_state(state):
    keys = ("ok", "error", "ready", "status", "reason", "pose", "frame_id", "units",
            "map_session_id", "bridge_session_id", "control_epoch", "manual_latched",
            "remote_active", "operator_paused", "owner_id", "fresh", "bridge_age_s", "source_age_s",
            "observation_stamp_ns", "distances", "active", "remaining_s", "deadline_monotonic_s",
            "direct_protocol", "motion_backend", "snapshot_id", "health", "waypoint_queue",
            "planning_bounds_m", "history", "observation_ages", "navigation_state_ok",
            "state_bridge_age_s", "state_source_age_s", "source_topics", "source_stamps_ns",
            "source_ages_s", "source_skew_s", "source_grid_topic",
            "esdf_reused", "esdf_age_s", "obstacles_age_s", "source_received_ages_s",
            "synchronized", "esdf_snapshot_reused", "freshness_basis",
            "manual_step", "restored", "restore_pending", "restore_count", "restored_from_session",
            "session_lineage", "deferred_writes", "lidar_available", "lidar_reason", "control")
    result = {key: state[key] for key in keys if key in state}
    for key in ("active_goal", "pending_goal", "last_goal"):
        if isinstance(state.get(key), dict):
            result[key] = {k: state[key][k] for k in ("goal_id", "status", "reason", "x", "y", "progress")
                           if k in state[key]}
    return result


def compact_map_geometry(geometry):
    """Expose the current image's projection, keeping audit detail server-side."""
    if not isinstance(geometry, dict):
        return None
    keys = ("width", "height", "plot_rect", "xmin", "xmax", "ymin", "ymax",
            "pixels_per_metre", "resolution_m", "x_right", "y_up", "pixel_reference",
            "view_shape", "circle", "crop_applied", "resampling_applied", "robot_marker")
    result = {key: copy.deepcopy(geometry[key]) for key in keys if key in geometry}
    transform = geometry.get("view_transform")
    if isinstance(transform, dict):
        result["view_transform"] = {key: copy.deepcopy(transform[key]) for key in (
            "mode", "source_size_px", "crop_rect_px", "scale_x", "scale_y") if key in transform}
    return result


class _PalmSampleWindow:
    """Apply the archived 2 s plateau criterion to distinct measured palm samples."""

    def __init__(self):
        self.samples = deque()

    def observe(self, at, position, error):
        if self.samples and not 0 < at - self.samples[-1][0] <= _PALM_SAMPLE_MAX_GAP_S:
            self.samples.clear()
        self.samples.append((at, position, error))
        # Keep one lower bracket for at-2 s, including nonuniform polling.
        while len(self.samples) > 1 and at - self.samples[1][0] >= 2:
            self.samples.popleft()

    def report(self, now):
        samples = self.samples
        span = samples[-1][0] - samples[0][0] if samples else 0.
        result = {"observation": "insufficient_continuous_feedback",
                  "window_distinct_samples": len(samples), "window_span_s": round(span, 3)}
        if not samples or now - samples[-1][0] > _PALM_SAMPLE_MAX_GAP_S or span < 2:
            return result
        axes = zip(*(position for _, position, _ in samples))
        diagonal = math.hypot(*(max(axis) - min(axis) for axis in axes))
        min_error = min(error for _, _, error in samples)
        times = [sample[0] for sample in samples]
        result.update(observation="sampled_stall" if diagonal <= .001 and min_error > .005
                      else "no_sampled_stall",
                      window_max_gap_s=max(b-a for a, b in zip(times, times[1:])),
                      position_box_diagonal_m=diagonal, window_min_position_error_m=min_error,
                      window_position_error_reduction_m=samples[0][2] - samples[-1][2])
        return result


class RobotRuntime:
    def __init__(self, backend="lidar", request=None, saved=None, checkpoint=None, clock=time.monotonic,
                 task_id=None, journal=None, controller=None, sonic_request=None):
        if backend not in ("lidar", "direct"):
            raise ValueError("backend must be lidar or direct")
        self.backend, self.request, self.clock = backend, request or transport, clock
        self.sonic_request = sonic_request or sonic_transport
        selection = active_selection()
        self.follow_controller = controller is None and selection["source"] != "environment"
        self.selection_key = (selection["source"], selection["controller"])
        self.controller = controller or selection["controller"]
        self.tools = (None if self.controller == ACTIVE_CONTROLLER
                      else catalogue(ACTIVE_POCKET_CAMERA, self.controller)[1])
        self.checkpoint = checkpoint or (lambda _: None)
        saved = saved or {}
        if saved and saved.get("backend") != backend:
            raise ValueError("session_backend_changed: use a separate CLI session")
        self.owner = saved.get("owner") or "codex_" + uuid.uuid4().hex
        # Task archives survive a stop/continue cycle, which rotates the owner
        # only to delimit cancellation. CLI supplies its stable --session name.
        self.task_id = (saved.get("task_id") or task_id or
                        os.getenv("LONGAN_NAVIGATION_TASK_ID") or self.owner)
        self.tokens = saved.get("tokens", {})
        self.records = saved.get("records", {})
        self.dispatched = saved.get("dispatched", False)
        self.lock = asyncio.Lock()
        # Serialize handoff, planning and dispatch.
        self.arm_lock = asyncio.Lock()
        self.arm_requests = {}
        self.arm_stop_generation = 0
        self.arm_step_generation = 0
        self.arm_model = None
        self.arm_end_effector = None
        self.arm_engaged = False
        self.arm_lease_id = None
        self.camera_lock = asyncio.Lock()
        self.phone_view_lock = asyncio.Lock()
        self.depth = None
        self.route_map = None
        self.route_screen = None
        self.phone_target = None
        # A supplied transport is also used by embedded callers and tests; they
        # can inject their own journal. Production MCP/CLI share this default.
        self.journal = journal
        self.journal_error = None
        if self.journal is None and request is None:
            try:
                self.journal = DecisionJournal("codex_tools")
            except Exception as exc:
                self.journal_error = type(exc).__name__
        safe_emit(self.journal, "runtime.started", task_id=self.task_id,
                  owner_id=self.owner, backend=self.backend, restored=bool(saved))

    def export(self):
        return {"version": 1, "backend": self.backend, "owner": self.owner, "task_id": self.task_id,
                "tokens": self.tokens, "records": self.records, "dispatched": self.dispatched}

    def save(self):
        self.checkpoint(self.export())

    def refresh_controller(self, state=None):
        """Follow the fusion launch record and fresh outlet feedback on automatic connections."""
        if not self.follow_controller:
            return
        selection = active_selection()
        key = (selection["source"], selection["controller"])
        selected = self.controller if key == self.selection_key else selection["controller"]
        self.selection_key = key
        control = (state or {}).get("control") or {}
        official = control.get("official") or {}
        live_official = control.get("controller") == "official" and (
            official.get("arm_sdk_available") is True or official.get("walking") is True)
        live_sonic = control.get("controller") == "sonic" and control.get("arm_available") is True
        # A passive or manually paused bridge still reports which outlet owns
        # the robot. Its receive age identifies the profile independently of
        # the walking/arm permits. The source flags stale before rounding age_s.
        age = control.get("age_s")
        recent_outlet = self.pose_number(age) and 0 <= age <= 1.0
        if (control.get("controller") in CONTROLLERS and control.get("reason") != "actuator_bridge_stale"
                and (recent_outlet or control.get("available") or live_official or live_sonic)):
            selected = control["controller"]
        if selected != self.controller:
            self.controller = selected
            self.tools = catalogue(ACTIVE_POCKET_CAMERA, selected)[1]

    async def rpc(self, payload, timeout_ms=4500):
        try:
            return await asyncio.to_thread(self.request, payload, timeout_ms)
        except Exception as exc:
            return failure("bridge_exception", detail=str(exc), transport_unknown=True)

    async def sonic_rpc(self, payload, timeout_ms=800):
        try:
            reply = await asyncio.to_thread(self.sonic_request, payload, timeout_ms)
            if isinstance(reply, dict):
                return reply
        except Exception:
            pass
        return failure("sonic_reply_unavailable", transport_unknown=True)

    async def state(self):
        return await self.rpc({"op": "lidar_state" if self.backend == "lidar" else "status"}, 800)

    def bind(self, state, view=None):
        self.refresh_controller(state)
        session_key = "map_session_id" if self.backend == "lidar" else "bridge_session_id"
        # With the lidar group down, the actuator bridge still answers: a direct
        # move only needs proof that this owner looked before moving.
        if not state.get("ok") and not (self.backend == "lidar" and isinstance(state.get("control"), dict)):
            return None
        if self.backend == "direct" and (not state.get(session_key) or "control_epoch" not in state):
            return None
        token = uuid.uuid4().hex
        entry = {session_key: state.get(session_key), "control_epoch": state.get("control_epoch"),
                 "created": self.clock(), "owner": self.owner, "controller": self.controller}
        pose = state.get("pose")
        if isinstance(pose, dict) and all(self.pose_number(pose.get(k)) for k in ("x", "y")):
            # Where the robot stood when this observation was taken.
            entry["pose"] = {"x": float(pose["x"]), "y": float(pose["y"])}
            if (self.backend == "lidar" and state.get("ok") and state.get("fresh", True)
                    and state.get("lidar_available", True) and entry[session_key]
                    and state.get("frame_id", "map") == "map" and self.pose_number(pose.get("yaw"))):
                entry["pose"]["yaw"] = float(pose["yaw"])
        if self.backend == "lidar":
            entry[session_key] = entry[session_key] or ""
            entry["control_epoch"] = entry["control_epoch"] or 0
        if view:
            entry.update(view=view, snapshot_id=state.get("snapshot_id"),
                         geometry=copy.deepcopy(state.get("views", {}).get(view)))
        self.tokens[token] = entry
        while len(self.tokens) > 128:
            del self.tokens[next(iter(self.tokens))]
        self.save()
        return token

    async def status(self, sections=None, detail=False):
        """The whole robot status. ``sections`` is what the model asked to see.

        The selection is recorded in the result and applied where the reply is
        written for the model (model_projection); callers in this process, the
        archive and a host around this runtime always get every part. Only the
        parts that cost a request of their own are read on demand: sensor
        health (``sensors``, or ``detail`` for callers in code) and the joint
        angles (``arm_joints``).
        """
        sections = list(sections) if sections else None
        want_sensors = detail or bool(sections and "sensors" in sections)
        reads = [self.state()]
        if want_sensors:
            reads.append(self.rpc("snapshot", 800))
        arm_profile = self.controller
        requested_arm = arm_enabled(arm_profile)
        if requested_arm:
            reads.append(self.arm_state(include_owner=False))
        replies = await asyncio.gather(*reads)
        state = replies[0]
        sensors = replies[1] if want_sensors else None
        token = self.bind(state)
        arm = None
        if arm_enabled(self.controller):
            arm = (replies[-1] if requested_arm and arm_profile == self.controller
                   else await self.arm_state(include_owner=False))
        result = {"ok": bool(state.get("ok")), "backend": self.backend,
                  "state": compact_state(state), "observation_token": token}
        if sections:
            result["sections"] = sections
        if arm is not None:
            result["arm"] = self.arm_summary(arm)
            if sections and "arm_joints" in sections:
                result["arm_joints"] = self.arm_joints(arm)
        changed = self.controller_changed(state)
        if changed is not None:
            result["controller_changed"] = changed
        if sensors is not None:
            result["sensors"] = {
                name: {key: value for key, value in record.items()
                       if key in {"age_ms", "fresh", "available", "ok", "error", "width", "height"}}
                for name, record in sensors.get("sensors", {}).items() if isinstance(record, dict)}
            if not sensors.get("ok"):
                result["sensor_error"] = sensors.get("error", "snapshot_unavailable")
        check_frames = bool(sections and "readiness" in sections)
        if check_frames or not result["ok"]:
            result["readiness"] = await self.readiness(state, result.get("arm"), check_frames)
        return result

    async def readiness(self, state, arm, check_frames):
        """Report what is observable even before the official tools appear in the catalogue."""
        control = state.get("control") or {}
        mode = control.get("controller")
        arm = arm or {}
        outlet_sdk = (control.get("official") or {}).get("arm_sdk_available")
        sdk_available = arm.get("arm_sdk_available", outlet_sdk)
        if arm.get("state") == "unavailable":
            sdk_available = None
        tools_visible = arm_enabled(self.controller)
        report = {
            "tools_loaded_for": self.controller,
            "reported_controller": mode,
            "ordinary_velocity_available": control.get("available") is True,
            "control_reason": control.get("reason") if control else state.get("error"),
            "lidar_available": state.get("lidar_available") is True,
            "lidar_reason": state.get("lidar_reason") or state.get("error"),
            "arm_tools_listed": tools_visible,
            "arm_state": arm.get("state"),
            "arm_sdk_available": sdk_available,
            "control_arm_sdk_available": outlet_sdk,
            "next_steps": [],
        }
        steps = report["next_steps"]
        if self.controller == "sonic":
            report["sonic_ready"] = arm.get("ready") is True
            report["sonic_shadow"] = arm.get("shadow")
            if control.get("walking_available") is False:
                report["scope"] = "stationary_sonic_palm"
                steps.append("当前 SONIC 配置只接受原地手臂目标。")
            if mode and mode != "sonic":
                steps.append("当前运动出口未选择 SONIC。")
        if not mode:
            steps.append("未收到可识别的运控反馈。")
        elif mode not in ("official", "sonic"):
            steps.append("需要调用手臂时，请操作员准备官方运控，随后重新获取工具清单。")
        elif not tools_visible:
            steps.append("当前工具清单未包含手臂工具。")
        if arm.get("state") == "unavailable":
            report["arm_reason"] = arm.get("reason")
            steps.append("手臂出口尚无可用状态。")
        elif arm:
            if arm.get("fault") or arm.get("hold"):
                report["arm_reason"] = arm.get("fault") or arm["hold"]
                steps.append("手臂出口报告保护或保持状态。")
            elif sdk_available is False:
                steps.append("当前手臂 SDK 未获准接入。")
            if mode != "sonic" and arm.get("end_effector") != "inspire_dfq":
                steps.append("手臂末端配置未设为 inspire_dfq。")
        if control.get("reason") in ("actuator_bridge_stale", "sdk_not_ready"):
            steps.append("运控出口反馈过期或未就绪。")
        if (state.get("operator_paused") or state.get("manual_latched") or state.get("remote_active")
                or control.get("reason") == "manual_takeover"
                or (control.get("reason") == "paused" and sdk_available is not True
                    and not arm.get("arm_regular_reserved"))):
            steps.append("运动被暂停或由手柄接管，等待操作员恢复。")
        if check_frames:
            sources = ["phone", "color", "depth"]
            if ACTIVE_POCKET_CAMERA in {"pocket3", "pocket4"}:
                sources.append(ACTIVE_POCKET_CAMERA)
            results = await asyncio.gather(*(self.observation(source) for source in sources),
                                           return_exceptions=True)
            report["frames"] = {}
            for source, item in zip(sources, results):
                if isinstance(item, Exception):
                    report["frames"][source] = {"available": False, "reason": type(item).__name__}
                    continue
                meta, images = item
                sample = {"available": bool(meta.get("ok") and images),
                          **{k: meta[k] for k in ("error", "age_ms", "fresh", "freshness_basis") if k in meta}}
                if source != "depth" and sample["available"]:
                    sample["freshness_basis"] = "receive_only"
                    stamp = meta.get("stamp_ns")
                    if type(stamp) is int:
                        capture_ms = (time.time_ns() - stamp) / 1e6
                        good = -50 <= capture_ms <= min(3000, meta.get("freshness_limit_ms", 2500))
                        sample.update(available=good, fresh=good, capture_age_ms=round(capture_ms),
                                      freshness_basis="receive_and_source")
                        if not good:
                            sample["error"] = "camera_capture_timestamp_stale"
                report["frames"][source] = sample
            if not any(f["available"] for key, f in report["frames"].items() if key in ("phone", "pocket3", "pocket4")):
                steps.append("手机和云台均无可用画面。")
            if tools_visible and self.controller == "official":
                from .arm_plan import ArmPlanError
                from .official_arm_ik import request_health
                try:
                    report["official_ik_available"] = await asyncio.to_thread(request_health)
                except ArmPlanError as exc:
                    report.update(official_ik_available=False, official_ik_reason=exc.code)
                    steps.append("官方 IK 服务未就绪。")
        return report

    def controller_changed(self, state):
        """The outlet now drives another controller than this connection was loaded for."""
        control = state.get("control") if isinstance(state, dict) else None
        live = control.get("controller") if isinstance(control, dict) else None
        if live not in CONTROLLERS or live == self.controller:
            return None
        return {"tools_loaded_for": self.controller, "running": live,
                "effect": "Use the running controller's profile for walking and arm tools. "
                          "Check the controller override if this connection is pinned."}

    async def observation(self, source):
        if source in {"map_grid", "map_local", "map_overview", "gps"}:
            return failure("source_temporarily_unavailable", source=source,
                           observation_token=None), []
        if source == "map_fused":
            if self.backend != "lidar":
                return failure("requires_lidar_backend", source=source), []
            data = await self.rpc({"op": "observe_lidar", "include_image": True, "view": "fused"})
            encoded = data.get("image_base64")
            result = copy.deepcopy({key: value for key, value in data.items()
                                    if key not in {"image_base64", "full_image_base64", "jpeg_base64",
                                                   "images", "views"}})
            # Geometry describes this image, not a second pixel-goal interface.
            # Do not replay selection policy cached in an older bridge's legend;
            # the current navigation manual is the model's policy source.
            legend = result.get("layer_legend")
            if isinstance(legend, dict):
                legend.pop("selection_guidance", None)
            source_geometry = data.get("views", {}).get("fused") or {}
            geometry = compact_map_geometry(source_geometry)
            usable = bool(encoded and data.get("ok") and data.get("fresh", True))
            result.update(source=source, view="fused", geometry=geometry,
                          robot_pixel=copy.deepcopy(source_geometry.get("robot_pixel", data.get("robot_pixel"))),
                          observation_token=self.bind(data, "fused") if usable else None)
            return result, ([{"data": encoded, "mime_type": "image/png", "source": source}]
                            if usable else [])
        if source == "depth":
            from .codex_depth import CodexDepthReader
            if self.depth is None:
                self.depth = CodexDepthReader()
            return await self.depth.read()
        if source in {"route_map", "route_screen"}:
            from .phone_navigation_map import PhoneNavigationMapReader
            reader = getattr(self, source)
            if reader is None:
                reader = PhoneNavigationMapReader(source)
                setattr(self, source, reader)
            return await reader.read()
        command = {"phone": "phone_image", "phone_hd": "phone_image_hd", "pocket3": "pocket3_image",
                   "pocket3_hd": "pocket3_image_hd", "pocket4": "pocket4_image", "pocket4_hd": "pocket4_image_hd",
                   "color": "realsense_color",
                   "route": "phone_navigation",
                   "camera_state": ACTIVE_POCKET_CAMERA + "_state"}[source]
        if source.startswith("pocket") or source == "camera_state":
            async with self.camera_lock:
                data = await self.rpc(command, 1500)
        else:
            data = await self.rpc(command, 1500)
        encoded = data.pop("jpeg_base64", None)
        mime = data.pop("mime_type", "image/jpeg")
        # Camera metadata is small already. Routes can contain every polyline
        # point; only the immediate guidance belongs in a decision context.
        if source == "route":
            data = {key: value for key, value in data.items() if key not in {"route", "polyline", "raw", "routes"}}
        return {**data, "source": source}, ([{"data": encoded, "mime_type": mime, "source": source}]
                if encoded and data.get("ok") and data.get("fresh", True) else [])

    async def observe(self, sources, include_state=False):
        has_map = "map_fused" in sources
        need_state = not has_map and (include_state or not any(
            token.get("owner") == self.owner for token in self.tokens.values()))
        tasks = [self.observation(source) for source in sources]
        if need_state:
            tasks.append(self.status())
        results = await asyncio.gather(*tasks)
        observations, images = [], []
        for metadata, frames in results[:len(sources)]:
            metadata["image_indices"] = list(range(len(images), len(images) + len(frames)))
            observations.append(metadata)
            images.extend(frames)
        data = {"ok": all(item.get("ok", False) for item in observations), "backend": self.backend,
                "observations": observations}
        if need_state:
            data["robot"] = results[-1]
        elif has_map and include_state:
            # Reuse the pose and queue from the image's own snapshot rather than
            # adding a state read which may already describe a later position.
            observed_map = observations[sources.index("map_fused")]
            data["robot"] = {"ok": bool(observed_map.get("ok")), "backend": self.backend,
                             "state": compact_state(observed_map),
                             "observation_token": observed_map.get("observation_token")}
        return data, images

    async def set_phone_navigation_target(self, args):
        from .phone_navigation_target import PhoneNavigationTargetWriter
        if self.phone_target is None:
            self.phone_target = PhoneNavigationTargetWriter()
        # Reuse the existing phone-only writer without importing legacy API
        # configuration or sending a robot bridge/control request.
        settings = SimpleNamespace(
            phone_navigation_target_enabled=os.getenv("PHONE_NAVIGATION_TARGET_ENABLED", "1").strip().lower()
                not in {"0", "false", "no", "off"},
            phone_navigation_target_reader=os.getenv("VLN_PHONE_NAVIGATION_TARGET_READER", ""),
            phone_navigation_target_python=os.getenv("VLN_PHONE_NAVIGATION_TARGET_PYTHON", ""))
        return await self.phone_target.send(args, settings)

    async def set_phone_navigation_view(self, args):
        from .phone_navigation_map import PhoneNavigationMapReader
        async with self.phone_view_lock:
            source = args.get("source", "route_map")
            reader = getattr(self, source)
            if reader is None:
                reader = PhoneNavigationMapReader(source)
                setattr(self, source, reader)
            return await reader.adjust(args)

    async def check_binding(self, token, strict=False):
        binding = self.tokens.get(token)
        if self.backend == "lidar" and not strict:
            # Lidar map coordinates do not require an observation permit. A
            # real saved geometry is required only when converting pixels.
            return binding or {"map_session_id": "", "control_epoch": 0, "created": self.clock()}
        if not binding or binding.get("owner") != self.owner:
            raise ValueError("observation_token_unknown: get robot_status or robot_observe")
        # The receiver atomically validates session/epoch, readiness and manual
        # control during submission. A preflight state RPC duplicates that check
        # and still races with takeover. A fixed token TTL forces redundant
        # images even when a map-frame goal remains meaningful. Carry the exact
        # observed binding through unchanged and let the receiver decide once.
        return binding

    @staticmethod
    def pose_number(value):
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)

    @staticmethod
    def pixel(binding, u, v):
        g = binding.get("geometry")
        if not g or binding.get("view") != "fused" or not binding.get("snapshot_id"):
            raise ValueError("map_image_token_required")
        left, top, right, bottom = g["plot_rect"]
        scale = g["pixels_per_metre"]
        inside = left <= u <= right and top <= v <= bottom
        if not math.isfinite(scale) or scale <= 0 or not inside:
            raise ValueError("pixel_outside_map")
        x, y = g["xmin"] + (u - left) / scale, g["ymax"] - (v - top) / scale
        if not (g["xmin"] <= x <= g["xmax"] and g["ymin"] <= y <= g["ymax"]):
            raise ValueError("pixel_outside_map")
        circle = g.get("circle")
        if g.get("view_shape") == "circle" and not circle:
            raise ValueError("invalid_circle_geometry")
        if circle and math.hypot(x - circle["x"], y - circle["y"]) > circle["radius_m"]:
            raise ValueError("pixel_outside_local_circle")
        return x, y

    async def motion(self, name, args, planned_for):
        relative = name == "robot_relative_goal"
        direct = name == "robot_move" or (relative and args["method"] == "direct")
        # The direct backend only drives joystick steps; the lidar backend takes
        # every queue tool and, through its single actuator outlet, manual steps.
        if self.backend == "direct" and not direct:
            return failure("backend_mismatch", required_backend="lidar", backend=self.backend)
        async with self.lock:
            rid = args["request_id"]
            signature_args = dict(args)
            if self.backend == "lidar" and "u" not in args and not direct and not relative:
                signature_args.pop("observation_token", None)
            signature = json.dumps([name, signature_args], sort_keys=True, allow_nan=False)
            if rid in self.records:
                if self.records[rid]["signature"] != signature:
                    return failure("request_id_conflict")
                return {**self.records[rid]["receipt"], "replayed": True}
            if any(r["receipt"].get("command_outcome_unknown") for r in self.records.values() if r["owner"] == self.owner):
                return failure("unresolved_motion: query or stop before a new command")
            sonic_state = None
            if planned_for == "sonic" and self.backend == "lidar" and name != "robot_remove_waypoints":
                sonic_state = await self.state()
                control = sonic_state.get("control") or {}
                if control.get("controller") == "sonic" and control.get("walking_available") is False:
                    return failure("sonic_stationary_only", dispatched=False, scope="stationary_sonic_palm")
            relative_goal = None
            if relative:
                forward = float(args.get("forward_m", 0))
                left = float(args.get("left_m", 0))
                if forward == 0 and left == 0:
                    return failure("empty_relative_goal", dispatched=False)
                if not direct and "speed_m_s" in args:
                    return failure("relative_goal_speed_requires_direct", dispatched=False)
                relative_goal = {"method": args["method"], "forward_m": forward, "left_m": left}
            move_plan = wire_segments = plan_receipt = None
            if direct:
                # Amounts become timed joystick segments here; nothing is sent
                # for a request the planner refuses.
                try:
                    segments = args.get("segments")
                    if relative:
                        segment = {"forward_m": forward, "left_m": left}
                        if "speed_m_s" in args:
                            segment["speed_m_s"] = args["speed_m_s"]
                        segments = [segment]
                    move_plan, wire_segments = plan_move(segments, planned_for)
                except MovePlanError as exc:
                    return failure(exc.code, detail=str(exc), dispatched=False)
                if self.backend == "direct" and planned_for == "sonic":
                    return failure("sonic_requires_odometry_bridge", dispatched=False)
                if self.backend == "direct" and len(wire_segments) != 1:
                    return failure("direct_backend_single_segment", dispatched=False)
                # Prepare the response before dispatch. Odometry segments have a
                # nominal duration; calibrated stick segments may have per-axis notes.
                segment_fields = ("index", "forward_m", "left_m", "turn_deg", "speed",
                                  "duration_s", "nominal_duration_s", "notes")
                plan_receipt = {key: move_plan[key] for key in (
                    "total_duration_s", "predicted_body_displacement", "warnings", "tracking")
                    if key in move_plan}
                plan_receipt["segments"] = [
                    {key: segment[key] for key in segment_fields if key in segment}
                    for segment in move_plan["segments"]]
            token = args.get("observation_token")
            if relative and not direct and token is None:
                token = self.bind(sonic_state if sonic_state is not None else await self.state())
                if token is None:
                    return failure("relative_goal_pose_unavailable", dispatched=False)
            # A manual step requires an observation of this owner. A relative
            # lidar target uses the pose recorded in the same map and epoch.
            binding = await (self.check_binding(token, strict=True)
                             if direct or relative else self.check_binding(token))
            if direct:
                self.refresh_controller()
                if self.controller != planned_for or binding.get("controller") != planned_for:
                    return failure("observation_controller_changed", dispatched=False,
                                   detail="get robot_status or robot_observe for a new observation_token")
            if relative and not direct:
                pose = binding.get("pose") or {}
                if ("yaw" not in pose or not binding.get("map_session_id")
                        or binding.get("control_epoch", 0) <= 0):
                    return failure("relative_goal_pose_unavailable", dispatched=False)
                cosine, sine = math.cos(pose["yaw"]), math.sin(pose["yaw"])
                target_xy = (pose["x"] + forward * cosine - left * sine,
                             pose["y"] + forward * sine + left * cosine)
            # Preserve uniqueness if binding providers are overridden to yield.
            if rid in self.records:
                return failure("request_id_conflict")
            if len(self.records) >= 4096:
                return failure("session_receipt_limit: stop and start a new session")
            wire_id = hashlib.sha256((self.owner + ":" + rid).encode()).hexdigest()[:32]
            if self.backend == "direct":
                payload = {"op": "direct_step", "owner_id": self.owner, "request_id": wire_id,
                           "bridge_session_id": binding["bridge_session_id"], "control_epoch": binding["control_epoch"],
                           **{key: float(wire_segments[0][key]) for key in ("lx", "ly", "rx", "duration_s")}}
            elif direct:
                payload = {"op": "manual_step", "owner_id": self.owner, "request_id": wire_id,
                           "map_session_id": binding.get("map_session_id", ""), "reason": args["reason"],
                           "segments": wire_segments,
                           "plan": move_plan,
                           # The joystick values only mean these amounts on this controller;
                           # the bridge refuses them when the outlet drives the other one.
                           "controller": planned_for,
                           "archive_context": {"task_id": self.task_id, "request_id": rid, "tool": name}}
            else:
                queue_operation = {"robot_set_final": 2, "robot_append_final": 5, "robot_add_waypoint": 1,
                                   "robot_remove_waypoints": 3}.get(name)
                payload = {"op": "manage_lidar_queue_v2" if queue_operation else "set_lidar_goal",
                           "owner_id": self.owner, "map_session_id": binding.get("map_session_id", ""),
                           "control_epoch": binding.get("control_epoch", 0), "reason": args["reason"]}
                if queue_operation:
                    payload.update(request_id=wire_id, operation=queue_operation)
                    if name == "robot_set_final":
                        payload["clear_intermediates"] = args["clear_intermediates"]
                    if name == "robot_remove_waypoints":
                        payload["ids"] = args["ids"]
                    else:
                        payload.update(waypoint_id=args["waypoint_id"], before_id=args.get("before_id", ""))
                else:
                    payload["goal_id"] = wire_id
                if name != "robot_remove_waypoints":
                    if relative:
                        x, y = target_xy
                    elif "u" in args:
                        x, y = self.pixel(binding, args["u"], args["v"])
                    else:
                        x, y = args["x"], args["y"]
                    payload.update(x=float(x), y=float(y), has_yaw="yaw_deg" in args,
                                   yaw=math.radians(args.get("yaw_deg", 0)))
                    # Bind decision evidence to a picture already returned to this
                    # owner. Metric goals still need no token or extra sensor read.
                    archive_binding = binding if binding.get("view") == "fused" else None
                    if not relative and not token:
                        archive_binding = next((entry for entry in reversed(list(self.tokens.values()))
                            if entry.get("owner") == self.owner and entry.get("view") == "fused"
                            and entry.get("snapshot_id")), None)
                    payload["archive_context"] = {"task_id": self.task_id,
                                                  "request_id": rid, "tool": name}
                    if archive_binding is not None:
                        payload["archive_context"].update(
                            source_snapshot_id=archive_binding.get("snapshot_id"),
                            map_session_id=archive_binding.get("map_session_id"))
            receipt = failure("receipt_pending", command_outcome_unknown=True, request_id=rid, command_id=wire_id)
            record = {"signature": signature, "wire_id": wire_id, "owner": self.owner,
                      "backend": self.backend, "receipt": receipt}
            if direct and self.backend == "lidar":
                # Served by the actuator bridge, which outlives lidar restarts.
                record["channel"] = "control"
            self.records[rid] = record
            self.dispatched = True
            self.save()  # write-ahead: a killed CLI must never blindly resubmit
            submitted_at = self.clock()
            reply = await self.rpc(payload)
            if name == "robot_append_final" and reply.get("error") in {
                    "unknown request", "unknown_navigation_operation", "unknown_operation",
                    "navigation_queue_choice_unsupported"}:
                # Appending must be atomic at the receiver. An older endpoint
                # cannot be emulated with separate intermediate/final writes.
                reply = {**reply, **failure("navigation_queue_append_unsupported")}
            elif payload["op"] == "manage_lidar_queue_v2" and reply.get("error") in {
                    "unknown request", "unknown_navigation_operation"}:
                # An older running bridge must not silently drop the new
                # clear/retain choice or receive a fallback motion request.
                reply = failure("navigation_queue_choice_unsupported", dispatched=False)
            elif payload["op"] == "manual_step" and reply.get("error") in {
                    "unknown request", "unknown_navigation_operation", "lidar_backend_disabled"}:
                # A bridge without the manual-step op never started anything.
                reply = failure("manual_step_unsupported", dispatched=False)
            if self.backend == "direct" and reply.get("error") in {"map_session_changed", "control_epoch_changed"}:
                reply = {**reply, "receiver_error": reply["error"], "error": "control_changed"}
            uncertain = (reply.get("command_outcome_unknown") or reply.get("transport_unknown") or "accepted" not in reply or
                         reply.get("error") == "navigation_service_timeout")
            record["receipt"] = {**reply, "request_id": rid, "command_id": wire_id,
                                 "command_outcome_unknown": bool(uncertain), "waited_for_arrival": False,
                                 "timing": {"observation_to_submit_ms": round(max(0, submitted_at - binding["created"]) * 1000, 2),
                                            "submit_to_receipt_ms": round((self.clock() - submitted_at) * 1000, 2)}}
            # The model decided from a pose it read earlier; say how stale that
            # was and how far the robot moved meanwhile.
            record["receipt"]["observation_age_s"] = round(max(0.0, submitted_at - binding["created"]), 1)
            if relative_goal is not None:
                record["receipt"]["relative_goal"] = relative_goal
            seen, now_pose = binding.get("pose"), reply.get("dispatch_pose") or reply.get("start_pose")
            if (isinstance(seen, dict) and isinstance(now_pose, dict)
                    and all(isinstance(now_pose.get(k), (int, float)) for k in ("x", "y"))
                    and now_pose.get("map_session_id") in (None, "", binding.get("map_session_id"))):
                record["receipt"]["moved_since_observation_m"] = round(
                    math.hypot(now_pose["x"] - seen["x"], now_pose["y"] - seen["y"]), 2)
            if plan_receipt is not None:
                record["receipt"]["plan"] = plan_receipt
                # The adapter echoes the raw joystick segments; the plan above replaces them.
                record["receipt"].pop("segments", None)
            if self.backend == "lidar":
                record["receipt"]["snapshot_id"] = payload.get("archive_context", {}).get(
                    "source_snapshot_id", binding.get("snapshot_id"))
                if "x" in payload:
                    record["receipt"]["target"] = {"x": payload["x"], "y": payload["y"]}
            self.save()
            return record["receipt"]

    async def query(self, request_id):
        record = self.records.get(request_id)
        if not record:
            return failure("request_id_unknown")
        if record["backend"] in ("sonic_arm", "sonic_arm_release"):
            return await self.sonic_arm_query(record)
        if record["backend"] in ("arm", "arm_step"):
            return failure("request_id_unknown")
        if record.get("closed"):
            return record["receipt"]
        if record["backend"] == "camera":
            return dict(record["receipt"])
        if record.get("channel") == "control":
            payload = {"op": "query_manual_step", "goal_id": record["wire_id"]}
        elif record["backend"] == "lidar":
            payload = {"op": "query_lidar_goal", "goal_id": record["wire_id"]}
        else:
            payload = {"op": "direct_query", "request_id": record["wire_id"], "owner_id": record["owner"]}
        reply = await self.rpc(payload)
        if reply.get("found") is True:
            # Facts only the submission knew survive a progress refresh.
            archive = {key: record["receipt"][key] for key in
                       ("radar_archive", "plan", "predicted_end", "relative_goal")
                       if key in record["receipt"]}
            if "relative_goal" in archive and "target" in record["receipt"]:
                archive["target"] = record["receipt"]["target"]
            reply = {key: value for key, value in reply.items() if key != "segments"}
            record["receipt"] = {**archive, **reply, "request_id": request_id, "command_id": record["wire_id"],
                                 "command_outcome_unknown": bool(reply.get("command_outcome_unknown"))}
            self.save()
            return record["receipt"]
        if "radar_archive" in reply:
            record["receipt"]["radar_archive"] = reply["radar_archive"]
            self.save()
        return {**record["receipt"], "query": reply, "current_status_unknown": True}

    async def _stop_walking(self, reason):
        async with self.lock:
            if not self.dispatched:
                if self.backend == "direct":
                    self.tokens.clear()
                self.save()
                return {"ok": True, "cancelled": False, "reason": "no_session_motion"}
            fences = []
            if self.backend == "lidar":
                for record in self.records.values():
                    if (record.get("owner") == self.owner and record.get("backend") == "lidar"
                            and record.get("receipt", {}).get("command_outcome_unknown")):
                        op = "cancel_manual_step" if record.get("channel") == "control" else "cancel_lidar_goal"
                        cancelled = await self.rpc({"op": op, "goal_id": record["wire_id"],
                                                    "owner_id": self.owner, "reason": reason})
                        if cancelled.get("dispatched") is False and op == "cancel_manual_step":
                            # No actuator bridge: nothing of this request can be moving.
                            cancelled = {**cancelled, "ok": True}
                        fences.append({"command_id": record["wire_id"], **cancelled})
            payload = ({"op": "cancel_lidar_goal", "goal_id": "", "owner_id": self.owner, "reason": reason}
                       if self.backend == "lidar" else {"op": "direct_cancel", "owner_id": self.owner, "reason": reason})
            reply = await self.rpc(payload)
            if self.backend == "lidar" and any(record.get("channel") == "control" and record["owner"] == self.owner
                                               for record in self.records.values()):
                # Stop both ways of moving. A component that is not running has
                # nothing to stop; its refusal to receive is not a failed stop.
                direct = await self.rpc({"op": "cancel_manual_step", "goal_id": "", "owner_id": self.owner,
                                         "reason": reason})
                lidar_ok = bool(reply.get("ok")) or reply.get("dispatched") is False
                direct_ok = bool(direct.get("ok")) or direct.get("dispatched") is False
                reply = {**reply, "ok": lidar_ok and direct_ok, "lidar_stop": dict(reply),
                         "direct_stop": direct,
                         "manual_step_cancelled": bool(direct.get("manual_step_cancelled"))}
            if fences:
                reply = {**reply, "unresolved_cancellations": fences}
                if not all(fence.get("ok") for fence in fences):
                    reply.update(ok=False, command_outcome_unknown=True)
            if reply.get("ok"):
                # Owner labels identify this cancellation scope, not permission.
                for record in self.records.values():
                    if record["owner"] == self.owner and record["backend"] not in ("camera", "arm", "arm_step", "sonic_arm", "sonic_arm_release"):
                        record["closed"] = True
                        record["receipt"].update(ok=True, status="cancelled", command_outcome_unknown=False, reason=reason)
                self.owner = "codex_" + uuid.uuid4().hex
                if self.backend == "direct":
                    self.tokens.clear()
                self.dispatched = False
                self.save()
            return {**reply, "scope": "this_session"}

    async def camera(self, args, name="robot_camera"):
        if name == "set_pocket3_control":
            from .pocket3_control import validate_control_request
            validate_control_request(args)
        async with self.camera_lock:
            rid = args["request_id"]
            signature = json.dumps([name, args], sort_keys=True)
            if rid in self.records:
                if self.records[rid]["signature"] != signature:
                    return failure("request_id_conflict"), []
                return {**self.records[rid]["receipt"], "replayed": True}, []
            if len(self.records) >= 4096:
                return failure("session_receipt_limit"), []
            record = {"signature": signature, "owner": self.owner, "backend": "camera",
                      "receipt": failure("camera_outcome_unknown", may_have_applied=True)}
            self.records[rid] = record
            self.save()
            if name == "set_pocket3_control":
                metadata = await self.rpc({"op": "pocket3_control", **args})
                record["receipt"] = {**metadata, "request_id": rid}
                self.save()
                return record["receipt"], []
            from .pocket3_observation import Pocket3Observer
            observer = Pocket3Observer()
            metadata, frames = await observer.observe(
                {key: value for key, value in args.items() if key != "request_id"}, self.rpc)
            # Where the returned picture was taken from, at the top of the receipt.
            for frame in frames.values():
                for key in ("robot_pose", "gimbal", "view_heading"):
                    if key in frame:
                        metadata.setdefault(key, frame[key])
                break
            record["receipt"] = {**metadata, "request_id": rid}
            self.save()
            return record["receipt"], [{"source": "pocket3" if stream == "low" else "pocket3_hd", "data": frame["jpeg_base64"],
                                        "mime_type": frame.get("mime_type", "image/jpeg")}
                                       for stream, frame in frames.items()]

    async def pocket4_view(self, args):
        """Move the Pocket 4 gimbal/zoom, wait for arrival, then return a frame taken after it."""
        from .pocket4_control import validate_view_request
        image = args.get("image", "low")
        control = {key: args[key] for key in ("pan_deg", "tilt_deg", "zoom", "relative") if key in args}
        validate_view_request(control)
        async with self.camera_lock:
            rid = args["request_id"]
            signature = json.dumps(["set_pocket4_view", args], sort_keys=True)
            if rid in self.records:
                if self.records[rid]["signature"] != signature:
                    return failure("request_id_conflict"), []
                return {**self.records[rid]["receipt"], "replayed": True}, []
            if len(self.records) >= 4096:
                return failure("session_receipt_limit"), []
            record = {"signature": signature, "owner": self.owner, "backend": "camera",
                      "receipt": failure("camera_outcome_unknown", may_have_applied=True)}
            self.records[rid] = record
            self.save()
            reply = await self.rpc({"op": "pocket4_view", **control}, 6000)
            receipt = {**reply, "request_id": rid}
            frames = []
            if reply.get("accepted") and reply.get("arrived") and image != "none":
                command, source = ("pocket4_image", "pocket4") if image == "low" else ("pocket4_image_hd", "pocket4_hd")
                after = int(reply.get("settled_at_unix_ns") or reply.get("issued_at_unix_ns") or 0)
                deadline = self.clock() + 2.5
                frame = {}
                while True:
                    frame = await self.rpc(command, 1500)
                    if frame.get("ok") and frame.get("fresh", True) and int(frame.get("stamp_ns") or 0) >= after:
                        break
                    if self.clock() >= deadline:
                        break
                    await asyncio.sleep(0.2)
                taken_after = bool(frame.get("ok") and frame.get("fresh", True)
                                   and int(frame.get("stamp_ns") or 0) >= after)
                receipt["image"] = {"source": source, "ok": bool(taken_after and frame.get("jpeg_base64")),
                                    "taken_after_move": taken_after,
                                    "width": frame.get("jpeg_width"), "height": frame.get("jpeg_height"),
                                    "error": frame.get("error")}
                if taken_after and frame.get("jpeg_base64"):
                    frames = [{"source": source, "data": frame["jpeg_base64"],
                               "mime_type": frame.get("mime_type", "image/jpeg")}]
            record["receipt"] = receipt
            self.save()
            return receipt, frames

    # ---- arms (official controller only) --------------------------------------
    def arm_owner(self):
        # Stable for the life of the session: robot_stop rotates `owner` to delimit
        # walking commands, but the arms stay taken across it.
        return "arm_" + self.task_id

    async def arm_step(self, args):
        """Issue one body-frame adjustment under the current hand reservation."""
        rid = args["request_id"]
        axes = {key: args.get(key, 0) for key in ("forward_m", "left_m", "turn_deg")}
        if not valid_arm_step(**axes):
            return failure("invalid_arm_step", dispatched=False)
        signature = json.dumps(["robot_arm_step", args], sort_keys=True, allow_nan=False)
        existing = self.records.get(rid)
        if existing:
            if existing["signature"] != signature:
                return failure("request_id_conflict")
            return {**existing["receipt"], "replayed": True}
        generation = self.arm_step_generation
        owner = self.arm_owner()
        state = await self.rpc({"op": "arm_state", "owner": owner}, 1000)
        reservation = state.get("arm_reservation_id")
        sequence = state.get("arm_step_sequence")
        arm = state.get("arm") or {}
        if (not reservation or type(sequence) is not int or not 0 < sequence < (1 << 64) or
                not arm.get("engaged") or arm.get("state") not in ("holding", "moving")):
            return failure(state.get("error") or "arm_step_requires_engaged_arm", dispatched=False)
        self.close_released_steps(current_reservation=reservation)
        active = [r for r in self.records.values() if r["backend"] == "arm_step" and not r.get("closed")]
        for prior in active:
            await self.arm_step_update(prior, "arm_step_query")
        if generation != self.arm_step_generation:
            return failure("arm_step_cancelled_before_dispatch", dispatched=False)
        existing = self.records.get(rid)
        if existing:
            if existing["signature"] != signature:
                return failure("request_id_conflict")
            return {**existing["receipt"], "replayed": True}
        if any(r["backend"] == "arm_step" and not r.get("closed") for r in self.records.values()):
            return failure("arm_step_pending", dispatched=False)
        if len(self.records) >= 4096:
            return failure("session_receipt_limit: stop and start a new session")
        record = {"signature": signature, "owner": owner, "wire_id": sequence,
                  "backend": "arm_step", "reservation_id": reservation,
                  "receipt": {**failure("receipt_pending"), "request_id": rid,
                              "command_outcome_unknown": True, "requested": axes,
                              "displacement_verified": False}}
        self.records[rid] = record
        self.save()
        return await self.arm_step_update(record, "arm_step", **axes)

    async def arm_step_update(self, record, operation, **axes):
        if record.get("closed"):
            return dict(record["receipt"])
        payload = {"op": operation, "owner": record["owner"], "id": record["wire_id"],
                   "reservation_id": record["reservation_id"], **axes}
        reply = await self.rpc(payload, 1000)
        if record.get("closed"):  # A concurrent poll/stop already received the final answer.
            return dict(record["receipt"])
        prior = record["receipt"]
        status = reply.get("status")
        if reply.get("stop_unconfirmed"):
            result = {"ok": False, "accepted": True, "status": "interrupted", "stop_unconfirmed": True,
                      "error": "arm_step_stop_unconfirmed", "command_outcome_unknown": True}
        elif reply.get("accepted") and status in ("finished", "interrupted", "executing"):
            result = {"ok": status != "interrupted", "accepted": True, "status": status,
                      "command_outcome_unknown": False}
            record["closed"] = status != "executing"
        elif (operation == "arm_step" and reply.get("accepted") is False and
              reply.get("dispatched") is False and not reply.get("transport_unknown")):
            result = {**failure(reply.get("error") or "arm_step_refused"), "status": "rejected",
                      "dispatched": False, "command_outcome_unknown": False}
            record["closed"] = True
        else:
            result = {"ok": False, "error": reply.get("error") or "arm_step_unconfirmed",
                      "status": "outcome_unknown", "command_outcome_unknown": True}
        record["receipt"] = {**result, "request_id": prior["request_id"], "requested": prior["requested"],
                             "displacement_verified": False}
        self.save()
        return dict(record["receipt"])

    async def cancel_arm_steps(self):
        self.arm_step_generation += 1
        records = [r for r in self.records.values() if r["backend"] == "arm_step" and not r.get("closed")]
        replies = []
        for record in records:
            result = await self.arm_step_update(record, "arm_step_cancel")
            deadline = self.clock() + 1.0
            while result.get("status") == "executing" and self.clock() < deadline:
                await asyncio.sleep(0.05)
                result = await self.arm_step_update(record, "arm_step_query")
            replies.append(result)
        return replies

    def close_released_steps(self, current_reservation=None):
        # A confirmed handback or a new reservation fences commands from the old lease.
        for record in self.records.values():
            if (record["backend"] == "arm_step" and not record.get("closed") and
                    record["reservation_id"] != current_reservation):
                record["closed"] = True
                record["receipt"].update(lease_ended=True, ok=False, status="outcome_unknown",
                                         command_outcome_unknown=True)

    def load_arm_model(self, end_effector):
        from .arm_kinematics import ArmModel
        if self.arm_model is None or self.arm_end_effector != end_effector:
            self.arm_model, self.arm_end_effector = ArmModel.load(end_effector), end_effector
        return self.arm_model

    async def arm_state(self, *, include_owner=True):
        if self.controller == "sonic":
            reply = await self.sonic_rpc({"op": "status"})
            return {**reply, "sonic": True} if reply.get("ok") else {
                "unavailable": reply.get("error", "sonic_unavailable")}
        payload = {"op": "arm_state"}
        if include_owner:
            payload["owner"] = self.arm_owner()
        reply = await self.rpc(payload, 1000)
        arm = reply.get("arm") if isinstance(reply, dict) else None
        if isinstance(arm, dict) and reply.get("ok"):
            return {**arm, "reservation_id": reply.get("arm_reservation_id"), "lease_id": reply.get("arm_lease_id")}
        return {"unavailable": reply.get("error", "arm_outlet_unavailable") if isinstance(reply, dict)
                else "arm_outlet_unavailable"}

    def arm_summary(self, arm):
        """What the model needs about the arms: who holds them and where the hands are."""
        if "unavailable" in arm:
            return {"engaged": False, "state": "unavailable", "reason": arm["unavailable"]}
        if arm.get("sonic"):
            return {"state": arm.get("mode"), "ready": arm.get("ready") is True,
                    "reason": arm.get("reason"), "shadow": arm.get("shadow"),
                    "qualification": arm.get("qualification"), "frame": "pelvis",
                    **({"scope": "stationary_sonic_palm", "standing_envelope": arm.get("standing_envelope")}
                       if arm.get("walking_available") is False else {}),
                    "reference_point": "sonic_palm", "hands": arm.get("hands", {})}
        result = {"engaged": bool(arm.get("engaged")), "state": arm.get("state"),
                  "end_effector": arm.get("end_effector"), "frame": "body"}
        if arm.get("fault"):
            result["fault"] = arm["fault"]
        if arm.get("hold") not in (None, "none"):
            result["hold"] = arm["hold"]
        controller = arm.get("controller")
        if isinstance(controller, dict):
            result["arm_sdk_available"] = controller.get("arm_sdk_available", controller.get("walking")) is True
            if "arm_regular_reserved" in controller:
                result["arm_regular_reserved"] = bool(controller["arm_regular_reserved"])
            if controller.get("walking") is False:
                result["controller_walking"] = False
            if controller.get("state") == "arms_only":
                result["scope"] = "stationary"
            if controller.get("admission_mode") in ("qualified", "integration"):
                result["admission_mode"] = controller["admission_mode"]
            if controller.get("motion_validated") is False:
                result["motion_validated"] = False
            if controller.get("motion_range") in ("model_joint_limits", "engage_anchor"):
                result["motion_range"] = controller["motion_range"]
            if controller.get("collision_policy") in ("planned_only", "runtime_checked"):
                result["collision_policy"] = controller["collision_policy"]
            if isinstance(controller.get("measured_collision_check_enabled"), bool):
                result["measured_collision_check_enabled"] = controller["measured_collision_check_enabled"]
        # In pelvis space use the measured waist even for an arm command.
        measured, commanded = arm.get("q"), arm.get("q_cmd")
        joints = measured
        if arm.get("engaged") and isinstance(measured, list) and isinstance(commanded, list):
            if len(measured) == len(commanded) == 17:
                joints = measured[:3] + commanded[3:]
        try:
            import numpy as np
            model = self.load_arm_model(arm.get("end_effector") or active_end_effector())
            q = np.array(joints, dtype=float)
            if q.shape == (17,) and np.all(np.isfinite(q)):
                result.update(_hand_poses(model, q))
        except Exception as exc:
            result["position_error"] = type(exc).__name__
        trajectory = arm.get("trajectory")
        if isinstance(trajectory, dict) and trajectory.get("active"):
            result["moving"] = {"remaining_s": trajectory.get("remaining_s")}
        return result

    def arm_joints(self, arm):
        """Joint angles of the waist and both arms, measured and (while the arms are held) commanded."""
        if "unavailable" in arm:
            return {"state": "unavailable", "reason": arm["unavailable"]}
        if arm.get("sonic"):
            joints = arm.get("q_rad")
            if (not isinstance(joints, list) or len(joints) != 29 or
                    not all(self.pose_number(value) for value in joints)):
                return {"state": "unavailable", "reason": "sonic_joint_feedback_unavailable"}
            source = "synthetic" if arm.get("shadow") is True else "measured"
            return {"unit": "rad", "feedback_source": source,
                    source: {"waist": joints[12:15], "left": joints[15:22], "right": joints[22:29]}}
        result = {"unit": "rad"}

        def split(values):
            return {"waist": [round(float(v), 3) for v in values[:3]],
                    "left": [round(float(v), 3) for v in values[3:10]],
                    "right": [round(float(v), 3) for v in values[10:17]]}

        measured, commanded = arm.get("q"), arm.get("q_cmd")
        if isinstance(measured, list) and len(measured) == 17:
            result["measured"] = split(measured)
            if isinstance(arm.get("joint_state_age_s"), (int, float)):
                result["age_s"] = round(float(arm["joint_state_age_s"]), 3)
            try:
                import numpy as np
                model = self.load_arm_model(arm.get("end_effector") or active_end_effector())
                q = np.array(measured, dtype=float)
                if np.all(np.isfinite(q)):
                    # Where the hands really are; the `arm` part reports the commanded pose while they are held.
                    result["hands_measured"] = _hand_poses(model, q)
            except Exception as exc:
                result["position_error"] = type(exc).__name__
        else:
            result["measured"] = None
        if arm.get("engaged") and isinstance(commanded, list) and len(commanded) == 17:
            result["commanded"] = split(commanded)
            if isinstance(arm.get("tracking_error_rad"), (int, float)):
                result["tracking_error_rad"] = round(float(arm["tracking_error_rad"]), 3)
        torque = {}
        for field, label in (("tau_ff", "feedforward"), ("tau_est", "estimated")):
            values = arm.get(field)
            if isinstance(values, list) and len(values) == 17 and all(
                    isinstance(value, (int, float)) and math.isfinite(value) for value in values):
                torque[label] = split(values)
        if torque and arm.get("gravity_required"):
            result["torque_nm"] = torque
            result["gravity_valid"] = arm.get("gravity_valid") is True
        return result

    async def arm_move(self, args):
        """Plan a hand move and dispatch it to the arm outlet."""
        rid = args["request_id"]
        orientation = None
        if any(key in args for key in _ARM_RPY_FIELDS):
            try:
                angles = [args[key] for key in _ARM_RPY_FIELDS]
                if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in angles):
                    raise ValueError("invalid angle")
                orientation = [math.radians(v) for v in angles]
            except (KeyError, ValueError, OverflowError):
                return failure("invalid_arm_orientation", dispatched=False)
        signature = json.dumps(["robot_arm_move", args], sort_keys=True, allow_nan=False)
        record = self.records.get(rid)
        if record:
            if record["signature"] != signature:
                return failure("request_id_conflict")
            return {**record["receipt"], "replayed": True}
        existing = self.arm_requests.get(rid)
        if existing:
            if existing["signature"] != signature:
                return failure("request_id_conflict")
            return {**await asyncio.shield(existing["task"]), "replayed": True}
        if len(self.records) >= 4096:
            return failure("session_receipt_limit: stop and start a new session")
        for other_id, request in self.arm_requests.items():
            if other_id not in self.records and not request.get("superseded_by"):
                request["superseded_by"] = rid
        request = {"signature": signature}
        self.arm_requests[rid] = request
        try:
            request["task"] = asyncio.create_task(self.arm_move_request(
                args, request, orientation, self.arm_stop_generation))
            return await request["task"]
        finally:
            del self.arm_requests[rid]

    async def arm_move_request(self, args, request, orientation, stop_generation):
        from .arm_plan import ArmPlanError, measured_relative_target, planning_seed
        from .official_arm_ik import request_health, request_plan
        rid = args["request_id"]
        signature = request["signature"]

        def interrupted():
            return stop_generation != self.arm_stop_generation or request.get("superseded_by")

        async with self.arm_lock:
            if rid in self.records:
                if self.records[rid]["signature"] != signature:
                    return failure("request_id_conflict")
                return {**self.records[rid]["receipt"], "replayed": True}
            if len(self.records) >= 4096:
                return failure("session_receipt_limit: stop and start a new session")
            def cancelled_before_dispatch():
                if rid in self.records:
                    return failure("request_id_conflict", dispatched=False)
                receipt = {**failure("arm_move_cancelled_before_dispatch", dispatched=False),
                           "request_id": rid, "status": "cancelled"}
                if request.get("superseded_by"):
                    receipt.update(reason="superseded", superseded_by=request["superseded_by"])
                self.records[rid] = {"signature": signature, "owner": self.owner, "backend": "arm",
                                     "receipt": receipt}
                self.save()
                return receipt
            if interrupted():
                return cancelled_before_dispatch()
            arm = await self.arm_state()
            if "unavailable" in arm:
                return failure("arm_unavailable", reason=arm["unavailable"], dispatched=False)
            if arm.get("arm_motion_policy") != "joint_trajectory":
                return failure("arm_outlet_update_required", dispatched=False)
            if interrupted():
                return cancelled_before_dispatch()
            arm, replaced, error = await self.arm_replace_motion(arm, rid)
            if interrupted():
                return cancelled_before_dispatch()
            if error:
                return error
            try:
                await asyncio.to_thread(request_health)
            except ArmPlanError as exc:
                if interrupted():
                    return cancelled_before_dispatch()
                return failure(exc.code, detail=str(exc), dispatched=False)
            if interrupted():
                return cancelled_before_dispatch()
            transition = {}
            if not arm.get("engaged"):
                # Take the arms where they are; the plan then starts from a pose that holds still.
                taken = await self.rpc({"op": "arm_engage", "owner": self.arm_owner()}, ARM_MODE_RPC_MS)
                if "mode_transition" in taken:
                    transition["mode_transition"] = taken["mode_transition"]
                if not taken.get("accepted"):
                    for key in ("arm_engage_dispatched", "arm_engage_outcome_unknown"):
                        if key in taken:
                            transition[key] = taken[key]
                    if taken.get("arm_engage_outcome_unknown") or taken.get("transport_unknown"):
                        self.arm_engaged = True
                        self.save()
                    if interrupted():
                        receipt = cancelled_before_dispatch()
                        receipt.update(transition)
                        self.save()
                        return receipt
                    return failure("arm_unavailable", reason=taken.get("error", "arm_engage_refused"),
                                   dispatched=False, **transition)
                self.arm_engaged = True
                self.arm_lease_id = taken.get("arm_lease_id")
                self.save()
                if stop_generation != self.arm_stop_generation:
                    # A stop may precede the acknowledgement of a newly sent
                    # engage. Give that late ownership back before returning.
                    handback = await self.arm_handback("stopped_during_engage")
                    receipt = cancelled_before_dispatch()
                    receipt["handback"] = handback
                    if handback and not (handback.get("accepted") or handback.get("ok")):
                        receipt["arm_outcome_unknown"] = True
                        if handback.get("reservation_id"):
                            self.records[rid]["reservation_id"] = handback["reservation_id"]
                    self.save()
                    return receipt
                if interrupted():
                    return cancelled_before_dispatch()
            # Health checks and handoff can take time. Read the arm again for the
            # actual planning sample and for current ownership.
            arm = await self.arm_state()
            if arm.get("state") == "engaging":
                # Taken a moment ago, by this call or the previous one: wait for the blend-in.
                arm = await self.arm_wait_holding(arm)
            if interrupted():
                return cancelled_before_dispatch()
            if "unavailable" in arm:
                return failure("arm_unavailable", reason=arm["unavailable"], dispatched=False, **transition)
            if arm.get("state") in ("released", "releasing"):
                # Handed back while it was being taken (the controller stopped walking, feedback was lost).
                return failure("arm_unavailable", reason=arm.get("fault") or "arm_released", dispatched=False,
                               **transition)
            if arm.get("state") != "holding":
                return failure("arm_busy", state=arm.get("state"), dispatched=False, **transition)
            if arm.get("hold") not in (None, "", "none"):
                return failure(arm["hold"], dispatched=False, **transition)
            controller = arm.get("controller") or {}
            if controller.get("arm_sdk_available") is False:
                return failure("arm_unavailable", reason="arm_sdk_unavailable", dispatched=False, **transition)
            if controller.get("arm_regular_reserved") and not arm.get("reservation_id"):
                return failure("arm_reservation_owner_mismatch", dispatched=False, **transition)
            self.arm_engaged = True
            if arm.get("lease_id") != self.arm_lease_id:
                self.arm_lease_id = arm.get("lease_id")
                self.save()
            try:
                model = self.load_arm_model(arm.get("end_effector") or active_end_effector())
                seed = planning_seed(arm, model)
                xyz = [args["x"], args["y"], args["z"]]
                relative = bool(args.get("relative"))
                if replaced and relative:
                    xyz, orientation = measured_relative_target(arm, model, args["side"], xyz, orientation)
                    relative = False
                plan = await asyncio.to_thread(
                    request_plan, model.end_effector, seed, args["side"], xyz, relative=relative,
                    speed_m_s=args.get("speed_m_s"), orientation_rpy_rad=orientation)
            except ArmPlanError as exc:
                # Nothing was sent: the arm keeps holding where it is.
                if interrupted():
                    return cancelled_before_dispatch()
                facts = dict(exc.facts)
                for key in ("target_rpy", "nearest_rpy"):
                    if key + "_rad" in facts:
                        facts[key + "_deg"] = _degrees(facts.pop(key + "_rad"))
                return failure(exc.code, detail=str(exc), dispatched=False, side=args["side"],
                               **facts, **transition)
            if interrupted():
                return cancelled_before_dispatch()
            if rid in self.records:  # An independent body step may have claimed it during IK.
                return failure("request_id_conflict", dispatched=False)
            wire_id = hashlib.sha256((self.arm_owner() + ":" + rid).encode()).hexdigest()[:32]
            record = {"signature": signature, "wire_id": wire_id, "owner": self.owner, "backend": "arm",
                      "receipt": failure("receipt_pending", arm_outcome_unknown=True, request_id=rid)}
            pelvis_target = {"side": args["side"], "xyz": plan["target_xyz_m"],
                             "rpy": plan.get("target_rpy_rad"), "waist_reference": plan["q_start"][:3]}
            self.records[rid] = record
            self.save()  # write-ahead: a killed client must never blindly resubmit
            reply = await self.rpc({"op": "arm_move", "owner": self.arm_owner(), "id": wire_id,
                                    "reason": args["reason"], "start": plan["q_start"][3:],
                                    "points": plan["points"], "dt": plan["dt"],
                                    "pelvis_target": pelvis_target}, 2000)
            if record["receipt"].get("status") in ("finished", "cancelled", "interrupted", "rejected"):
                return dict(record["receipt"])
            if "accepted" not in reply or reply.get("transport_unknown") or reply.get("outcome_unknown"):
                record["receipt"] = {**failure(reply.get("error", "arm_outlet_timeout"), arm_outcome_unknown=True),
                                     "request_id": rid}
                self.save()
                return record["receipt"]
            if not reply["accepted"]:
                record["receipt"] = {**failure(reply.get("error", "arm_move_refused"),
                                               dispatched=reply.get("dispatched") is not False,
                                               accepted=False, status="rejected"), "request_id": rid,
                                     **{key: reply[key] for key in ("joint", "blocking", "waypoint") if key in reply}}
                self.save()
                return record["receipt"]
            self.arm_update_receipt(rid, record, reply)
            self.save()
        return dict(record["receipt"])

    async def arm_replace_motion(self, arm, rid):
        """Fence delayed writes and confirm this session's previous trajectory has stopped."""
        owner = self.arm_owner()
        trajectory = arm.get("trajectory") or {}
        moving = arm.get("state") == "moving"
        if (moving or trajectory.get("active")) and trajectory.get("owner") != owner:
            return arm, False, failure("arm_reservation_owner_mismatch", dispatched=False)
        controller = arm.get("controller") or {}
        if (arm.get("state") in ("moving", "holding") and controller.get("arm_regular_reserved") and
                controller.get("arm_sdk_available") and not arm.get("reservation_id")):
            return arm, False, failure("arm_reservation_owner_mismatch", dispatched=False)
        handed_back = (arm.get("state") == "released" and not arm.get("engaged") and
                       arm.get("handback_confirmed") is True and arm.get("weight") == 0)
        if handed_back and (self.arm_engaged or self.arm_lease_id):
            self.arm_engaged = False
            self.arm_lease_id = None
            self.close_released_steps()
            self.save()
        replaced = moving or (trajectory.get("owner") == owner and trajectory.get("reason") == "superseded")
        active_id = trajectory.get("id") if trajectory.get("active") else None
        fenced_ids = set()
        for old_id, record in self.records.copy().items():
            if record["backend"] != "arm":
                continue
            wire_id = record.get("wire_id")
            if not wire_id:
                if not record["receipt"].get("arm_outcome_unknown") or record.get("handback_observed"):
                    continue
                if not handed_back:
                    return arm, False, failure("previous_arm_operation_unconfirmed",
                                               previous_request_id=old_id, dispatched=False,
                                               reason="arm_handback_unconfirmed", state=arm.get("state"))
                if not (record.get("reservation_id") or record.get("release_acknowledged")):
                    return arm, False, failure("previous_arm_operation_unconfirmed",
                                               previous_request_id=old_id, dispatched=False,
                                               reason="unfenced_handback",
                                               recovery="use a new arm session with a distinct owner")
                # The old reply remains unknown. This observed handback and the
                # reservation fence establish that it cannot act on a new lease.
                record["handback_observed"] = True
                self.save()
                continue
            if wire_id != active_id and not record["receipt"].get("arm_outcome_unknown"):
                continue
            # A named cancel also creates a tombstone if a delayed request has not arrived yet.
            record["replacement_request_id"] = record["receipt"].get("superseded_by", rid)
            self.save()
            fence = await self.rpc({"op": "arm_cancel", "id": wire_id, "owner": owner, "reason": "superseded"}, 1500)
            if not fence.get("ok"):
                return arm, False, failure("arm_replacement_unconfirmed", previous_request_id=old_id,
                                           reason=fence.get("error"), dispatched=False)
            final = await self.rpc({"op": "arm_query", "id": wire_id}, 1000)
            if (not final.get("found") or final.get("owner") != owner or
                    final.get("status") not in ("cancelled", "finished", "rejected", "interrupted")):
                return arm, False, failure("arm_replacement_unconfirmed", previous_request_id=old_id,
                                           dispatched=False)
            if wire_id == active_id:
                active_id = None
            self.arm_update_receipt(old_id, record, final)
            if final.get("status") == "cancelled" and final.get("reason") in ("superseded", "cancelled_before_acceptance"):
                replaced = True
            fenced_ids.add(wire_id)
            self.save()
            arm = await self.arm_state()
        if active_id is not None:
            return arm, False, failure("arm_motion_not_in_session", dispatched=False)
        deadline = self.clock() + 2.0
        while arm.get("state") == "moving" and self.clock() < deadline:
            current = arm.get("trajectory") or {}
            if (current.get("owner") != owner or current.get("id") not in fenced_ids or
                    current.get("status") not in ("cancelled", "interrupted")):
                return arm, False, failure("arm_replacement_unconfirmed", dispatched=False)
            await asyncio.sleep(0.04)
            arm = await self.arm_state()
        if arm.get("state") == "moving" or "unavailable" in arm:
            return arm, False, failure("arm_replacement_unconfirmed", reason=arm.get("unavailable"), dispatched=False)
        return arm, replaced, None

    async def arm_wait_holding(self, arm):
        """Follow the arm outlet until the weight has blended in, or it gave the arms back."""
        deadline = self.clock() + 4.0
        while arm.get("state") == "engaging" and self.clock() < deadline:
            await asyncio.sleep(0.05)
            arm = await self.arm_state()
        return arm

    def arm_update_receipt(self, rid, record, reply):
        """Keep only the outlet disposition needed for fencing and deduplication."""
        status = reply.get("status")
        record["receipt"] = {"request_id": rid, "ok": status in ("executing", "finished"),
                             "status": status, "reason": reply.get("reason"),
                             "accepted": reply.get("accepted", status != "rejected"),
                             "arm_outcome_unknown": False}
        if status == "rejected":
            record["receipt"]["error"] = reply.get("error") or "arm_move_refused"
        if status == "cancelled" and record.get("replacement_request_id"):
            record["receipt"]["superseded_by"] = record["replacement_request_id"]

    async def arm_query(self, request_id, record):
        if not record.get("wire_id") or not record["receipt"].get("accepted") and \
                not record["receipt"].get("arm_outcome_unknown"):
            return dict(record["receipt"])
        if record["receipt"].get("status") in ("finished", "interrupted", "cancelled"):
            return dict(record["receipt"])
        polled = await self.rpc({"op": "arm_query", "id": record["wire_id"]}, 1000)
        if record["receipt"].get("status") in ("finished", "interrupted", "cancelled", "rejected"):
            return dict(record["receipt"])
        if polled.get("found") is True:
            self.arm_update_receipt(request_id, record, polled)
            self.save()
            return dict(record["receipt"])
        if polled.get("found") is False and polled.get("error") == "request_id_unknown":
            # A delayed write can still arrive; a named cancellation fences it before replacement.
            record["receipt"] = {**failure("arm_move_unconfirmed", arm_outcome_unknown=True),
                                 "request_id": request_id}
            self.save()
            return dict(record["receipt"])
        return {**record["receipt"], "query": polled, "current_status_unknown": True}

    @staticmethod
    def arm_outlet_absent(reply):
        """The bridge found no arm outlet listening: nothing was sent and no arm outlet can be moving an arm.

        Only this exact answer means that. A request held back anywhere else on
        the way (a wrapper's task gate, an older bridge) says nothing about the arm.
        """
        return reply.get("dispatched") is False and reply.get("error") == "arm_outlet_unavailable"

    async def arm_stop(self, reason):
        """Fence pending writes and stop this bridge generation."""
        self.arm_stop_generation += 1
        steps = asyncio.create_task(self.cancel_arm_steps())
        records = [record for record in self.records.values() if record["backend"] == "arm" and record.get("wire_id")]
        fenced, stopped = True, False
        for record in records:
            if record["receipt"].get("arm_outcome_unknown"):
                # Its reply was lost: it may still be on its way. Named explicitly, the
                # outlet refuses it if it arrives after this stop.
                fence = await self.rpc({"op": "arm_cancel", "owner": self.arm_owner(), "id": record["wire_id"],
                                        "reason": reason}, 1500)
                fenced = fenced and (bool(fence.get("ok")) or self.arm_outlet_absent(fence))
                stopped = stopped or bool(fence.get("cancelled"))
        reply = await self.rpc({"op": "arm_cancel", "owner": self.arm_owner(), "id": "", "reason": reason}, 1500)
        if self.arm_outlet_absent(reply):
            reply = {**reply, "ok": True, "cancelled": False}
        result = {"ok": bool(reply.get("ok")) and fenced, "cancelled": stopped or bool(reply.get("cancelled"))}
        stopped_steps = await steps
        if not stopped_steps and reply.get("arm_step_stop"):
            stop_reply = reply["arm_step_stop"]
            result["arm_step_stop"] = stop_reply
            if stop_reply.get("outcome_unknown") or stop_reply.get("status") not in ("finished", "interrupted"):
                result["ok"] = False
        if stopped_steps:
            result["arm_steps"] = stopped_steps
            result["ok"] &= all(not r.get("command_outcome_unknown") and r.get("status") != "executing"
                                for r in stopped_steps)
            result["cancelled"] |= any(r.get("status") == "interrupted" and not r.get("stop_unconfirmed")
                                       for r in stopped_steps)
        if reply.get("error"):
            result["error"] = reply["error"]
        if result["ok"]:
            for record in records:
                if record["receipt"].get("arm_outcome_unknown") or record["receipt"].get("status") == "executing":
                    rid = record["receipt"]["request_id"]
                    settled = await self.arm_query(rid, record)
                    if settled.get("arm_outcome_unknown") or settled.get("status") == "executing":
                        record["receipt"].update(ok=False, status="cancelled", reason=reason,
                                                 arm_outcome_unknown=False)
            self.save()
        return result

    async def arm_handback(self, reason):
        """Release an engagement whose acknowledgement arrived after cancellation."""
        if not self.arm_engaged:
            return None
        payload = {"op": "arm_release", "owner": self.arm_owner(), "reason": reason, "force": False}
        if self.arm_lease_id:
            payload["reservation_id"] = self.arm_lease_id
        reply = await self.rpc(payload, ARM_MODE_RPC_MS)
        result = {key: reply[key] for key in (
            "ok", "accepted", "error", "released", "mode_restore_confirmed", "restored_mode") if key in reply}
        if payload.get("reservation_id"):
            result["reservation_id"] = payload["reservation_id"]
        safe_emit(self.journal, "runtime.shutdown_arm_release", task_id=self.task_id, result=result)
        if reply.get("released", reply.get("accepted")) or self.arm_outlet_absent(reply):
            self.arm_engaged = False
            self.arm_lease_id = None
            if reply.get("mode_restore_confirmed"):
                self.close_released_steps()
            self.save()
        return result

    async def arm_release(self, args):
        """Confirm both arms are lowered and still before normal official handback."""
        from .arm_handback import wait_lowered
        rid = args["request_id"]
        signature = json.dumps(["robot_arm_release", args], sort_keys=True)
        if rid in self.arm_requests:
            return failure("request_id_conflict")
        # A normal release follows the lowering operation, including its path
        # search. Only an explicit stop may cancel that operation.
        generation = self.arm_stop_generation
        async with self.arm_lock:
            if rid in self.records:
                if self.records[rid]["signature"] != signature:
                    return failure("request_id_conflict")
                return {**self.records[rid]["receipt"], "replayed": True}
            if len(self.records) >= 4096:
                return failure("session_receipt_limit: stop and start a new session")
            record = {"signature": signature, "owner": self.owner, "backend": "arm",
                      "receipt": failure("receipt_pending", arm_outcome_unknown=True, request_id=rid)}
            self.records[rid] = record
            self.save()
            await self.cancel_arm_steps()
            arm = await self.arm_state()
            problem = None
            lowered = False
            if generation != self.arm_stop_generation:
                problem = "arm_release_interrupted"
            elif arm.get("fault"):
                problem = arm["fault"]
            elif "unavailable" in arm:
                problem = arm["unavailable"]
            elif arm.get("engaged") or arm.get("state") in ("engaging", "moving", "holding"):
                problem = await wait_lowered(self, generation)
                lowered = problem is None
            elif arm.get("state") != "released" or arm.get("engaged") is not False:
                problem = "arm_lowering_state_unconfirmed"
            if generation != self.arm_stop_generation:
                problem = "arm_release_interrupted"
            if problem:
                record["receipt"] = {**failure(problem), "request_id": rid,
                                     "completed": False, "released": False,
                                     "arm_outcome_unknown": False}
                self.save()
                return dict(record["receipt"])
            payload = {"op": "arm_release", "owner": self.arm_owner(), "reason": args["reason"], "force": False}
            if self.arm_lease_id:
                record["reservation_id"] = payload["reservation_id"] = self.arm_lease_id
                self.save()
            reply = await self.rpc(payload, ARM_MODE_RPC_MS)
            record["release_acknowledged"] = reply.get("accepted") is True
            if self.arm_outlet_absent(reply):
                record["receipt"] = {**failure("arm_outlet_unavailable", dispatched=False),
                                     "request_id": rid, "released": False, "state": "unavailable",
                                     "arm_outcome_unknown": True, "completed": False}
            elif "accepted" not in reply or reply.get("transport_unknown") or reply.get("outcome_unknown"):
                record["receipt"] = {**failure(reply.get("error", "arm_outlet_timeout"), arm_outcome_unknown=True),
                                     "request_id": rid}
            elif not reply["accepted"]:
                record["receipt"] = {**failure(reply.get("error", "arm_release_refused")), "request_id": rid,
                                     "arm_outcome_unknown": False}
            elif "mode_restore_confirmed" in reply:
                confirmed = (reply.get("ok") is True and reply.get("released") is True
                             and reply.get("mode_restore_confirmed") is True
                             and not (reply.get("arm") or {}).get("fault"))
                record["receipt"] = {"request_id": rid, "ok": confirmed,
                                     "released": bool(reply.get("released")),
                                     "state": (reply.get("arm") or {}).get("state", "unknown"),
                                     "arm_outcome_unknown": not confirmed,
                                     **{key: reply[key] for key in ("mode_restore_confirmed", "restored_mode", "error")
                                        if key in reply}}
                if not confirmed:
                    record["receipt"].setdefault("error", "arm_official_handback_unconfirmed")
            else:
                arm, deadline = reply.get("arm") or {}, self.clock() + 4.0
                while arm.get("state") != "released" and self.clock() < deadline:
                    await asyncio.sleep(0.05)
                    arm = await self.arm_state()
                released = arm.get("state") == "released"
                # Older outlets can report that SDK ownership ended, but cannot
                # confirm the official locomotion mode was restored. Do not
                # turn that partial fact (or a manual takeover) into completion.
                record["receipt"] = {"ok": False, "request_id": rid, "released": released,
                                     "state": arm.get("state", "unknown"), "arm_outcome_unknown": True,
                                     "mode_restore_confirmed": False, "completed": False,
                                     "error": arm.get("fault") or ("arm_official_handback_unconfirmed" if released
                                                                   else "arm_release_not_confirmed")}
            if record["receipt"].get("released"):
                self.arm_engaged = False
                self.arm_lease_id = None
                if reply.get("mode_restore_confirmed"):
                    self.close_released_steps()
            if lowered:
                record["receipt"]["arms_lowered"] = True
            self.save()
            return record["receipt"]

    async def archive_information(self, name, args, data, images, requested_ns, returned_ns):
        """Hand returned camera and map pictures to the persistent bridge worker.

        Only an enqueue acknowledgement is awaited. No second sensor read,
        image conversion or local disk write happens in the model client.
        """
        selected = [{**frame, "image_index": index} for index, frame in enumerate(images)
                    if isinstance(frame, dict) and frame.get("source") in {
                        "map_fused", "phone", "phone_hd", "pocket3", "pocket3_hd", "pocket4", "pocket4_hd",
                        "route_map", "route_screen"}
                    and frame.get("data")]
        if not selected:
            return None
        observation_id = uuid.uuid4().hex
        try:
            payload = {"op": "archive_information", "observation_id": observation_id,
                       "task_id": self.task_id, "owner_id": self.owner, "tool": name,
                       "arguments": copy.deepcopy(args), "result": copy.deepcopy(data),
                       "requested_ns": requested_ns, "returned_ns": returned_ns,
                       "images": copy.deepcopy(selected)}
            reply = await asyncio.wait_for(self.rpc(payload, 800), timeout=0.8)
            description = reply.get("information_archive")
            if isinstance(description, dict) and description.get("status") in {
                    "queued", "saved", "skipped", "error", "dropped", "partial"}:
                return {"observation_id": observation_id, **description}
            error = reply.get("error", "invalid_archive_reply")
            if error in {"unknown request", "unknown_operation"}:
                error = "information_archive_unsupported"
            return {"status": "error", "error": error, "observation_id": observation_id}
        except Exception as exc:
            # An observational archive must never turn a valid read into a
            # failed read or make the caller lose images already obtained.
            return {"status": "error", "error": "information_archive_enqueue_failed",
                    "exception": type(exc).__name__, "observation_id": observation_id}

    async def call(self, name, args):
        """Record public tool activity without waiting for disk or another RPC.

        A call ID identifies an invocation, even when its request ID replays an
        existing receipt. Start/end retain the original owner across stop().
        """
        context = {"call_id": uuid.uuid4().hex, "task_id": self.task_id,
                   "owner_id": self.owner, "backend": self.backend, "tool": name}
        start = time.monotonic()
        safe_emit(self.journal, "tool.started", **context, arguments=args)
        try:
            data, images = await self._call(name, args)
        except BaseException as exc:
            safe_emit(self.journal,
                      "tool.cancelled" if isinstance(exc, asyncio.CancelledError) else "tool.failed",
                      **context, exception=type(exc).__name__,
                      elapsed_ms=round((time.monotonic() - start) * 1000, 2))
            raise
        # Images remain in their existing archives; the result contains exact
        # record/PNG paths, snapshot IDs and execution receipts when available.
        safe_emit(self.journal, "tool.completed", **context, result=data,
                  image_count=len(images),
                  images=[{"source": frame.get("source"), "mime_type": frame.get("mime_type")}
                          for frame in images if isinstance(frame, dict)],
                  elapsed_ms=round((time.monotonic() - start) * 1000, 2))
        return data, images

    async def _call(self, name, args):
        start = self.clock()
        requested_ns = time.time_ns()
        archive_args = None
        try:
            self.refresh_controller()
            validate(name, args, self.tools)
            if name in {"robot_observe", "robot_camera", "set_phone_navigation_view", "set_pocket4_view"}:
                archive_args = copy.deepcopy(args)
            if name in ARM_ACTIONS:
                if name == "robot_arm_step" and not valid_arm_step(
                        *(args.get(axis, 0) for axis in ("forward_m", "left_m", "turn_deg"))):
                    return failure("invalid_arm_step"), []
                data = await (self.submit_sonic_arm(name, args) if self.controller == "sonic"
                              else self.submit_arm(name, args))
                images = []
            elif name == "robot_status":
                data, images = await self.status(**args), []
            elif name == "robot_observe":
                data, images = await self.observe(**args)
            elif name == "set_phone_navigation_target":
                data, images = await self.set_phone_navigation_target(args), []
            elif name == "set_phone_navigation_view":
                data, images = await self.set_phone_navigation_view(args)
            elif name == "set_pocket4_view":
                data, images = await self.pocket4_view(args)
            elif name in ("robot_move", "robot_relative_goal", "robot_goal", "robot_set_final", "robot_append_final",
                          "robot_add_waypoint", "robot_remove_waypoints"):
                data, images = await self.motion(name, args, self.controller), []
            elif name == "robot_query":
                if args.get("wait_timeout_s"):
                    data = await self.wait_sonic_palm(args["request_id"], args["wait_timeout_s"])
                else:
                    async with self.lock:
                        data = await self.query(args["request_id"])
                images = []
            elif name == "robot_stop":
                if self.controller == "sonic":
                    data, images = await self.stop_sonic(args["reason"]), []
                else:
                    arm_submission = None
                    if arm_enabled(self.controller):
                        arm_submission = await self.submit_arm(name, args)
                    data, images = await self._stop_walking(**args), []
                    if arm_submission and not arm_submission.get("ok"):
                        data.update(ok=False, arm_stop_error=arm_submission["error"])
            else:
                data, images = await self.camera(args, name)
        except Exception as exc:
            # Invalid inputs are tool errors, not transport failures; avoid
            # returning schemas or giant instances from ValidationError.
            data, images = failure(str(exc).split("\n")[0][:500]), []
        returned_ns = time.time_ns()
        if archive_args is not None:
            archive = await self.archive_information(name, archive_args, data, images, requested_ns, returned_ns)
            if archive is not None:
                data = {**data, "information_archive": archive}
        data = {**data, "elapsed_ms": round((self.clock() - start) * 1000, 2)}
        return data, images

    async def submit_sonic_arm(self, tool, args):
        # Waiting is a per-call observation preference. It must never change
        # the stored command signature or send the same relative target twice.
        args = dict(args)
        wait_s = args.pop("wait_timeout_s", 0)
        result = await self.dispatch_sonic_arm(tool, args)
        if not wait_s or "command_id" not in result:
            return result
        return await self.wait_sonic_palm(args["request_id"], wait_s, result)

    async def wait_sonic_palm(self, request_id, wait_s, result=None):
        record = self.records.get(request_id)
        if record is None:
            return failure("request_id_unknown")
        if record["backend"] != "sonic_arm":
            return failure("wait_requires_sonic_palm_move")
        # A prior reached/feedback receipt is reversible. A read-only wait must
        # begin with a new status RPC, even if a previous call observed reach.
        if result is None:
            result = {}
        loop = asyncio.get_running_loop()
        start = loop.time()
        deadline = start + wait_s
        replayed = result.get("replayed")
        last_tick = first_error = best_error = latest_error = None
        samples = 0
        window = _PalmSampleWindow()
        received_at = start
        # Dispatch has released arm_lock. Another task can stop, release, or
        # replace the target at any time. Only status is polled here.
        while True:
            if record.get("closed"):
                result = record["receipt"]
                outcome = result["status"]
                break
            if result.get("shadow"):
                return {**result, "wait_outcome": "preview_only"}
            tick = _joint_sample_tick(result.get("feedback"))
            residual = result.get("position_residual_m")
            if (tick is not None and residual is not None and
                    (last_tick is None or 0 < (tick - last_tick) % 2**32 < 2**31)):
                latest_error = math.hypot(*residual)
                if samples == 0:
                    first_error = best_error = latest_error
                best_error = min(best_error, latest_error)
                last_tick = tick
                samples += 1
                window.observe(received_at, result["feedback"]["measured_pose"]["position_m"], latest_error)
            elif tick is None or residual is None:
                window.samples.clear()
            if result.get("completed") and result.get("status") == "reached":
                outcome = "reached"
                break
            remaining = deadline - loop.time()
            if remaining <= 0:
                if not result:
                    result = self.unknown_sonic_status(record, "sonic_status_poll_timeout")
                outcome = "timeout"
                break
            try:
                result = await asyncio.wait_for(self.sonic_arm_query(record), timeout=remaining)
                received_at = loop.time()
            except asyncio.TimeoutError:
                if record.get("closed"):
                    result = record["receipt"]
                    outcome = result["status"]
                    break
                result = self.unknown_sonic_status(record, "sonic_status_poll_timeout")
                window.samples.clear()
                outcome = "timeout"
                break
            if not record.get("closed") and not result.get("completed"):
                await asyncio.sleep(min(.1, max(0.0, deadline - loop.time())))

        progress = {"distinct_joint_samples": samples, "elapsed_s": round(loop.time() - start, 3)}
        progress.update(window.report(loop.time()))
        if samples:
            progress.update(first_position_error_m=first_error, last_position_error_m=latest_error,
                            best_position_error_m=best_error,
                            position_error_reduction_m=first_error - latest_error)
        result = {**result, "wait_outcome": outcome, "wait_progress": progress}
        if replayed:
            result["replayed"] = True
        if outcome == "timeout":
            result.update(ok=False, completed=False, error="sonic_palm_wait_timeout")
        return result

    def sonic_dispatch_problem(self, state, outlet, fence, release, preview):
        if fence != self.arm_stop_generation:
            return failure("sonic_arm_cancelled_before_dispatch", dispatched=False)
        if not outlet.get("ok"):
            return failure(outlet.get("error", "sonic_unavailable"), dispatched=False)
        shadow = outlet.get("shadow")
        if type(shadow) is not bool:
            return failure("sonic_output_mode_unknown", dispatched=False)
        if shadow != preview:
            return failure("sonic_shadow_requires_preview" if shadow else "sonic_preview_requires_shadow",
                           dispatched=False, shadow=shadow)
        if not release or preview:
            control = state.get("control") or {}
            if preview and (control.get("shadow") is not True or
                            control.get("boot_id") != outlet.get("boot_id") or
                            type(control.get("motion_epoch")) is not int or
                            control["motion_epoch"] != outlet.get("motion_epoch")):
                return failure("sonic_shadow_bridge_mismatch", dispatched=False)
            if (control.get("controller") != "sonic" or control.get("arm_available", control.get("available")) is not True or
                    any(state.get(key) for key in ("manual_latched", "remote_active", "operator_paused")) or
                    any(outlet.get(key) for key in ("manual_latched", "remote_active")) or
                    outlet.get("ready") is not True or
                    control.get("boot_id", outlet.get("boot_id")) != outlet.get("boot_id") or
                    control.get("motion_epoch", outlet.get("motion_epoch")) != outlet.get("motion_epoch") or
                    control.get("shadow", outlet.get("shadow")) != outlet.get("shadow")):
                return failure("sonic_not_ready", dispatched=False,
                               detail=outlet.get("reason") or control.get("reason"))
        boot_id = outlet.get("boot_id")
        if type(outlet.get("motion_epoch")) is not int or not isinstance(boot_id, str) or not boot_id:
            return failure("sonic_motion_epoch_unavailable", dispatched=False)
        return None

    def spatial_stationary_problem(self, state, outlet):
        control = state.get("control") or {}
        if (control.get("boot_id") != outlet["boot_id"] or type(control.get("motion_epoch")) is not int
                or control["motion_epoch"] != outlet["motion_epoch"] or control.get("shadow") is not False):
            return "spatial_sonic_bridge_epoch_unconfirmed"
        velocity = outlet.get("velocity_requested")
        if velocity is None and outlet.get("walking_available") is False:
            return None
        if not isinstance(velocity, list) or len(velocity) != 3 or not all(map(self.pose_number, velocity)):
            return "spatial_base_velocity_unavailable"
        if any(velocity):
            return "spatial_base_moving"
        return None

    def spatial_navigation_pose(self, state):
        pose = state.get("pose") or {}
        if (self.backend == "lidar" and state.get("ok") and state.get("fresh", True)
                and state.get("lidar_available", True) and state.get("frame_id", "map") == "map"
                and state.get("map_session_id") and all(self.pose_number(pose.get(k)) for k in ("x", "y", "yaw"))):
            return state["map_session_id"], (pose["x"], pose["y"]), pose["yaw"]

    async def dispatch_sonic_arm(self, tool, args):
        release = tool == "robot_arm_release"
        preview = args.get("preview") is True
        request_id = args["request_id"]
        signature = json.dumps([tool, args], sort_keys=True, allow_nan=False)
        fence = self.arm_stop_generation
        async with self.arm_lock:
            previous = self.records.get(request_id)
            if previous is not None:
                if previous["signature"] != signature:
                    return failure("request_id_conflict")
                return {**await self.sonic_arm_query(previous), "replayed": True}
            if len(self.records) >= 4096:
                return failure("session_receipt_limit")
            if not release and any(
                    record["backend"] in ("sonic_arm", "sonic_arm_release") and record["owner"] == self.owner
                    and not record.get("closed") and record["receipt"].get("command_outcome_unknown")
                    for record in self.records.values()):
                return failure("unresolved_sonic_arm_motion: query or stop before a new command", dispatched=False)
            state = {}
            if release and not preview:
                outlet = await self.sonic_rpc({"op": "status"})
            else:
                state, outlet = await asyncio.gather(self.state(), self.sonic_rpc({"op": "status"}))
            problem = self.sonic_dispatch_problem(state, outlet, fence, release, preview)
            if problem:
                return problem
            boot_id = outlet["boot_id"]
            step = None
            if "spatial_target" in args:
                if preview or outlet["shadow"]:
                    return failure("spatial_target_requires_physical_feedback", dispatched=False)
                problem = self.spatial_stationary_problem(state, outlet)
                if problem:
                    return failure(problem, dispatched=False)
                epoch = outlet["motion_epoch"]
                baseline = self.spatial_navigation_pose(state)
                try:
                    step = await asyncio.to_thread(read_spatial_target, args["spatial_target"], args["side"])
                except Exception as exc:
                    return failure("spatial_query_failed", detail=str(exc), dispatched=False)
                state, outlet = await asyncio.gather(self.state(), self.sonic_rpc({"op": "status"}))
                problem = self.sonic_dispatch_problem(state, outlet, fence, release, preview)
                if problem:
                    return problem
                if outlet["boot_id"] != boot_id or outlet["motion_epoch"] != epoch:
                    return failure("spatial_sonic_epoch_changed", dispatched=False)
                problem = self.spatial_stationary_problem(state, outlet)
                if problem:
                    return failure(problem, dispatched=False)
                current = self.spatial_navigation_pose(state)
                if (baseline is None) != (current is None):
                    return failure("spatial_navigation_pose_discontinuous", dispatched=False)
                if current is not None:
                    if current[0] != baseline[0]:
                        return failure("spatial_navigation_session_changed", dispatched=False)
                    if (math.dist(current[1], baseline[1]) > .01
                            or abs(math.remainder(current[2] - baseline[2], math.tau)) > math.radians(2)):
                        return failure("spatial_base_pose_changed", dispatched=False)
                if step.get("status") == "unavailable":
                    return failure("spatial_target_unavailable", reason=step.get("reason"), tracking_step=step,
                                   dispatched=False)
                try:
                    data = spatial_hand_target(args, step, outlet)
                except ValueError as exc:
                    hand = (outlet.get("hands") or {}).get(args["side"]) or {}
                    observation = {k: hand[k] for k in ("feedback_sample_tick", "feedback_source", "measured_pose")
                                   if k in hand}
                    return failure(str(exc), tracking_step=step, sonic_palm_observation=observation, dispatched=False)
            else:
                data = {} if release else hand_target(args, outlet)
            wire_id = hashlib.sha256((self.owner + ":" + request_id).encode()).hexdigest()[:32]
            shadow = outlet["shadow"]
            envelope = outlet.get("standing_envelope")
            if data is not None and not release and "speed_m_s" not in data and isinstance(envelope, dict):
                limit = envelope.get("speed_m_s")
                if not self.pose_number(limit) or limit <= 0:
                    return failure("sonic_standing_speed_unavailable", dispatched=False)
                data["speed_m_s"] = min(ARM_DEFAULT_SPEED_M_S, limit)
            metadata = {"request_id": request_id, "command_id": wire_id, "completed": False,
                        "controller": "sonic", "frame": "pelvis", "reference_point": "sonic_palm",
                        "shadow": shadow}
            if step is not None:
                metadata.update(side=args["side"], tracking_step=step)
            if data is None:
                receipt = {**metadata, "ok": True, "accepted": False, "dispatched": False,
                           "status": "within_tolerance", "command_outcome_unknown": False}
                self.records[request_id] = {"signature": signature, "backend": "sonic_arm", "owner": self.owner,
                                            "wire_id": wire_id, "closed": True, "receipt": receipt}
                self.save()
                return receipt
            payload = {"op": "arm_release" if release else "arm_move", "request_id": wire_id,
                       "boot_id": boot_id, "motion_epoch": outlet["motion_epoch"], **data}
            if preview:
                payload["preview"] = True
                metadata.update(preview=True, motor_output=False, feedback_source="synthetic")
            if outlet.get("walking_available") is False:
                metadata["scope"] = "stationary_sonic_palm"
            if not release:
                metadata.update(side=args["side"], target={key: value for key, value in data.items() if key != "side"})
            # Persist a pending receipt so retrying with the same logical request
            # cannot send another target after a client or transport failure.
            record = {"signature": signature, "wire_id": wire_id, "owner": self.owner,
                      "boot_id": boot_id, "motion_epoch": outlet["motion_epoch"], "submitted_at": self.clock(),
                      "backend": "sonic_arm_release" if release else "sonic_arm",
                      "receipt": {**metadata, **failure("receipt_pending", command_outcome_unknown=True)}}
            self.records[request_id] = record
            self.save()
            reply = await self.sonic_rpc(payload)
            if record.get("closed"):
                # Stop may be acknowledged while the submitted command's reply
                # is in flight. Its later acknowledgement cannot reopen motion.
                return record["receipt"]
            accepted = reply.get("ok") is True and reply.get("accepted") is True
            status = ("accepted" if accepted else
                      "outcome_unknown" if reply.get("transport_unknown") else "rejected")
            record["receipt"] = {**reply, **metadata, "accepted": accepted, "status": status,
                                 "dispatched": accepted, "command_outcome_unknown": status == "outcome_unknown"}
            if status == "rejected":
                record["closed"] = True
            self.save()
            return record["receipt"]

    async def sonic_arm_query(self, record):
        receipt = record["receipt"]
        if record.get("closed"):
            return receipt
        reply = await self.sonic_rpc({"op": "status"})
        if record.get("closed") or receipt is not record["receipt"]:
            # A stop, acknowledgement or another completed poll won the race.
            return record["receipt"]
        remotely_tracked = (reply.get("requests") or {}).get(record["wire_id"])
        hands = reply.get("hands") or {}
        same_boot = reply.get("boot_id") == record.get("boot_id")
        same_epoch = reply.get("motion_epoch") == record["motion_epoch"]
        confirmed_by_id = same_boot and remotely_tracked is not None
        if not reply.get("ok"):
            remotely_tracked = None
        elif not same_boot:
            remotely_tracked = {"status": "aborted", "reason": "sonic_restarted"}
        elif receipt.get("preview") and (reply.get("shadow") is not True or
                                         not same_epoch):
            remotely_tracked = {"status": "aborted", "reason": "sonic_preview_session_changed"}
        elif not same_epoch and (remotely_tracked or {}).get("status") in ("accepted", "tracking", "reached"):
            remotely_tracked = {"status": "aborted", "reason": "motion_epoch_changed"}
        elif remotely_tracked is None:
            if not same_epoch:
                remotely_tracked = {"status": "aborted", "reason": "motion_epoch_changed"}
            elif record["backend"] == "sonic_arm_release" and receipt.get("accepted"):
                states = [(hands.get(side) or {}).get("status") for side in ("left", "right")]
                if all(state == "released" for state in states):
                    remotely_tracked = {"status": "released"}
                elif all(state in ("releasing", "released") for state in states):
                    remotely_tracked = {"status": "releasing"}
        status = (remotely_tracked or {}).get("status")
        side = receipt.get("side")
        measured = hands.get(side) if side else None
        if (not same_boot or not same_epoch or not isinstance(measured, dict)
                or measured.get("request_id") != record["wire_id"]):
            measured = None
        physical_feedback = reply.get("shadow") is False and receipt["shadow"] is False
        physical_arm = record["backend"] == "sonic_arm" and receipt["shadow"] is False
        prior_tick = _joint_sample_tick(receipt.get("feedback"))
        tick = _joint_sample_tick(measured)
        observed_at = self.clock()
        query_error = reply.get("error") or "sonic_request_not_observed"
        require_fk = status == "reached" or measured is not None or receipt.get("feedback")
        if (physical_arm and status in ("tracking", "reached")
                and (not physical_feedback or reply.get("ready") is not True
                     or require_fk and (measured or {}).get("feedback_source") != "joint_fk")):
            remotely_tracked = None
            query_error = "sonic_joint_feedback_unavailable"
        if remotely_tracked is not None and physical_arm and status in ("tracking", "reached"):
            # Socket success alone says nothing about the order of LowState frames.
            # Once a tagged sample was seen, preserve it as the recovery anchor.
            if tick is None and (status == "reached" or prior_tick is not None):
                remotely_tracked = None
                query_error = "sonic_joint_tick_unavailable"
            elif tick is not None and prior_tick is not None:
                delta = (tick - prior_tick) % 2**32
                if delta >= 2**31 or (delta == 0 and status == "reached" and not receipt.get("completed")):
                    remotely_tracked = None
                    query_error = "awaiting_new_joint_feedback"
                elif (delta == 0 and "tracking_observed_at" in record
                      and observed_at - record["tracking_observed_at"] > _PALM_SAMPLE_MAX_GAP_S):
                    remotely_tracked = None
                    query_error = "sonic_joint_sample_stale"
        save_gap = False
        if (remotely_tracked is not None and "resume_after_tick" in record
                and status in ("accepted", "tracking", "reached")):
            # A status socket can recover before a joint sample does. Keep the
            # request alive, but do not certify the last sample twice. LowState
            # tick is uint32; half-range ordering permits a normal wrap.
            anchor = record["resume_after_tick"]
            usable = (physical_feedback and reply.get("ready") is True
                      and (measured or {}).get("feedback_source") == "joint_fk"
                      and tick is not None)
            if usable and anchor is not None and 0 < (tick - anchor) % 2**32 < 2**31:
                del record["resume_after_tick"]
            else:
                if usable and anchor is None:
                    record["resume_after_tick"] = tick
                    save_gap = True
                remotely_tracked = None
                query_error = "awaiting_new_joint_feedback"
        if remotely_tracked is None:
            return self.unknown_sonic_status(record, query_error, save_gap)
        completed = (status == "reached" and physical_feedback and
                     remotely_tracked.get("reason") == "measured_joint_fk" and
                     (measured or {}).get("feedback_source") == "joint_fk")
        if record["backend"] == "sonic_arm_release":
            completed = status == "released" and physical_feedback
        if status == "reached" and not completed:
            status = "tracking"
        reason = remotely_tracked.get("reason")
        if receipt["shadow"] and reason == "measured_joint_fk":
            reason = "synthetic_feedback"
        result = {**receipt, "ok": status not in {"aborted", "rejected", "cancelled", "superseded"},
                  "status": status, "completed": completed, "reason": reason}
        if confirmed_by_id:
            result.update(accepted=True, dispatched=True, command_outcome_unknown=False)
            for key in ("error", "transport_unknown"):
                result.pop(key, None)
        for key in _SONIC_OBSERVATION_FIELDS:
            result.pop(key, None)
        if same_boot and "submitted_at" in record:
            result["since_submission_s"] = round(observed_at - record["submitted_at"], 3)
        if measured is not None:
            result["feedback"] = measured
            limited = remotely_tracked.get("position_reference_limited")
            if (confirmed_by_id and status in ("tracking", "reached") and reply.get("ready") is True
                    and reply.get("shadow") is receipt["shadow"] and type(limited) is bool
                    and measured.get("feedback_source") == ("synthetic" if receipt["shadow"] else "joint_fk")):
                result["position_reference_limited"] = limited
        previous_at = record.pop("tracking_observed_at", None)
        if physical_feedback and status in ("tracking", "reached") and measured and measured.get("feedback_source") == "joint_fk":
            self.sonic_palm_observation(record, result, previous_at, observed_at)
        record["receipt"] = result
        if status in {"aborted", "rejected", "cancelled", "superseded", "released"}:
            record["closed"] = True
        self.save()
        return record["receipt"]

    def unknown_sonic_status(self, record, error, save_gap=False):
        # Reach is reversible. Both a failed status reply and a local polling
        # deadline open a gap in the sequence of observed hardware ticks.
        receipt = record["receipt"]
        if record["backend"] == "sonic_arm" and receipt["shadow"] is False and "resume_after_tick" not in record:
            record["resume_after_tick"] = _joint_sample_tick(receipt.get("feedback"))
            save_gap = True
        if record.pop("tracking_observed_at", None) is not None or save_gap:
            self.save()
        return {**{key: value for key, value in receipt.items() if key not in _SONIC_OBSERVATION_FIELDS},
                "ok": False, "current_status_unknown": True, "query_error": error,
                "last_known_status": receipt.get("status", "outcome_unknown"),
                "status": "unknown", "completed": False}

    def sonic_palm_observation(self, record, result, previous_at, observed_at):
        measured = result["feedback"]
        pose = measured.get("measured_pose") or {}
        position = pose.get("position_m")
        goal = (result.get("target") or {}).get("position_m")
        if (pose.get("frame_id") != "pelvis" or pose.get("reference_point") != "sonic_palm"
                or not all(isinstance(v, list) and len(v) == 3 and all(map(self.pose_number, v))
                           for v in (position, goal))):
            return
        # Signed XYZ correction from this palm to this request's resolved goal.
        residual = [wanted - actual for wanted, actual in zip(goal, position)]
        result["position_residual_m"] = residual
        result["feedback_sample_relation"] = "first_observation"
        record["tracking_observed_at"] = observed_at
        previous = record["receipt"]
        if previous_at is None or observed_at <= previous_at or "position_residual_m" not in previous:
            return
        prior = previous["feedback"]
        tick, last_tick = measured.get("feedback_sample_tick"), prior.get("feedback_sample_tick")
        tagged = all(type(t) is int and 0 <= t < 2**32 for t in (tick, last_tick))
        # rt/lowstate.tick is uint32 and wraps. A planner tick or another
        # status poll cannot create a distinct physical joint measurement.
        if tagged and tick == last_tick:
            result["feedback_sample_relation"] = "same_tick"
            record["tracking_observed_at"] = previous_at
            return
        result["feedback_sample_relation"] = "distinct_ticks" if tagged else "tick_unavailable"
        result["tracking_comparison"] = {
            "scope": "two_observations_only", "sample_count": 2,
            "basis": "distinct_lowstate_ticks" if tagged else "query_receipts_only",
            "query_interval_s": round(observed_at - previous_at, 3),
            "palm_displacement_m": math.dist(position, prior["measured_pose"]["position_m"]),
            "position_error_reduction_m": math.hypot(*previous["position_residual_m"]) - math.hypot(*residual)}

    async def stop_sonic(self, reason):
        self.arm_stop_generation += 1
        owner = self.owner
        walking, sonic = await asyncio.gather(self._stop_walking(reason),
                                               self.sonic_rpc({"op": "stop", "reason": reason}))
        accepted = sonic.get("ok") is True and sonic.get("accepted") is True
        if accepted:
            for record in self.records.values():
                if record.get("owner") == owner and record["backend"] in ("sonic_arm", "sonic_arm_release"):
                    if record.get("closed"):
                        continue
                    record["closed"] = True
                    record["receipt"].update(status="cancelled", completed=False,
                                             command_outcome_unknown=False, reason=reason)
                    for key in _SONIC_OBSERVATION_FIELDS:
                        record["receipt"].pop(key, None)
            self.save()
        return {**walking, "ok": bool(walking.get("ok")) and accepted,
                "status": "stop_requested" if accepted else "stop_unconfirmed",
                "sonic_stop": sonic}

    async def submit_arm(self, tool, args):
        reply = await self.rpc({"op": "arm_submit", "tool": tool, "args": args, "client": self.task_id}, 2000)
        if tool == "robot_stop":
            return reply if reply.get("ok") else {"ok": False, "error": reply.get("error") or "arm_dispatch_unavailable"}
        rid = args["request_id"]
        if reply.get("terminal") is True:
            return {key: value for key, value in reply.items() if key != "terminal"}
        if not reply.get("ok"):
            error = reply.get("error") or "arm_dispatch_unavailable"
            if error in ("unknown request", "unexpected_request"):
                error = "arm_dispatch_update_required"
            return {**reply, "ok": False, "completed": False, "request_id": rid, "error": error}
        # Each bridge call is short: waiting here leaves the bridge command lane,
        # other MCP sessions, and explicit stop/replacement requests responsive.
        deadline = time.monotonic() + COMPLETION_TIMEOUT_S + 30.0
        replayed = reply.get("replayed") is True
        while time.monotonic() < deadline:
            polled = await self.rpc({"op": "arm_submission_query", "client": self.task_id,
                                     "request_id": rid}, 2000)
            if polled.get("terminal") is True:
                result = {key: value for key, value in polled.items() if key != "terminal"}
                if replayed:
                    result["replayed"] = True
                return result
            if polled.get("error") in ("unknown request", "unexpected_request", "arm_dispatch_unavailable"):
                return {"ok": False, "completed": False, "request_id": rid,
                        "error": "arm_dispatch_update_required" if polled["error"] != "arm_dispatch_unavailable"
                                 else polled["error"], "arm_outcome_unknown": True}
            await asyncio.sleep(0.1)
        return {"ok": False, "completed": False, "request_id": rid, "status": "timed_out",
                "error": "arm_completion_timeout", "arm_outcome_unknown": True}

    async def close(self, cancel=True):
        safe_emit(self.journal, "runtime.closing", task_id=self.task_id,
                  owner_id=self.owner, cancel=cancel)
        try:
            if cancel:
                self.arm_stop_generation += 1
                pending = [record for record in self.records.values() if record["backend"] == "sonic_arm"
                           and record["owner"] == self.owner and not record.get("closed")]
                receipt, *hand_cancellations = await asyncio.gather(
                    self._stop_walking("codex_connection_closed"),
                    *(self.sonic_rpc({"op": "arm_cancel", "request_id": record["wire_id"],
                                      "boot_id": record["boot_id"], "motion_epoch": record["motion_epoch"]})
                      for record in pending))
                if hand_cancellations:
                    receipt["sonic_arm_cancel"] = hand_cancellations
                safe_emit(self.journal, "runtime.shutdown_stop", task_id=self.task_id,
                          result=receipt)
            if self.depth is not None:
                self.depth.close()
        finally:
            safe_emit(self.journal, "runtime.closed", task_id=self.task_id,
                      owner_id=self.owner)
            if self.journal is not None:
                try:
                    await asyncio.to_thread(self.journal.close, timeout=2)
                except Exception:
                    pass  # Log failures must not replace shutdown or cancellation.
