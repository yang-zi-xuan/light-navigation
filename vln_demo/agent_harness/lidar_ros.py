"""ROS Foxy side of the lidar RPC bridge (Python 3.8 compatible)."""
from collections import deque
import copy
import json
import math
import threading
import time
import uuid

from .decision_journal import safe_emit
from .lidar_deferred import WRITE_OPS, DeferredWrites, request_key
from .lidar_fused import (ESDF_TOPIC, LOCAL_GRID_TOPIC, OBSTACLES_TOPIC, InvalidFusedMap,
                          fused_observation, read_esdf, read_local_grid, read_obstacles)

# The local grid (wall outlines) is optional; a layer older than this is left out of the picture.
LOCAL_GRID_MAX_AGE_S = 5.0

# Served by the actuator bridge, not the lidar group.
MANUAL_OPS = frozenset({"manual_step", "query_manual_step", "cancel_manual_step"})
POINT_OPS = frozenset({"set_lidar_goal", "manage_lidar_queue", "manage_lidar_queue_v2"})


def outlet_controller(value):
    """Controller the actuator outlet drives: custom policy, official, or unknown."""
    return {"stick": "custom", "loco": "official", "sonic": "sonic"}.get(value.get("sink"), "unknown")


class LidarRosBridge:
    def __init__(self, node):
        from .ros_service_group import ServiceClientGroup
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from nav_msgs.msg import OccupancyGrid, Odometry
        from sensor_msgs.msg import PointCloud2
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from plan_interfaces.srv import (SubmitNavigationGoal, QueryNavigationGoal,
                                         CancelNavigationGoal, ManageFusionWaypointQueue)
        try:
            # Added with the persistent queue; an older installed overlay has no
            # manual-step service and must still serve every other operation.
            from plan_interfaces.srv import ManualStep
            from plan_interfaces.msg import ManualSegment
        except ImportError:
            ManualStep = ManualSegment = None
        self.manual_segment_type = ManualSegment
        self.node = node
        self.lock = threading.Lock()
        self.state_cache = None
        self.snapshot_cache = None
        self.layers = {}
        self.layer_errors = {}
        self.session_floor_ns = 0
        self.received = {}
        # Writes that arrive while the navigation group restarts are held here
        # and replayed in order from the serial command lane once it is back.
        self.deferred = DeferredWrites()
        self.restart_window_s = 30.0
        # Recording is observational only. Its worker outlives individual CLI
        # calls and never occupies the serial ROS command lane while drawing.
        self.archive = None
        self.archive_error = None
        # Pose trail for direct-move results and task overviews (about 5 Hz).
        self.pose_history = deque(maxlen=30000)
        self.point_pose_history = deque(maxlen=256)
        self.motion_archive = None
        try:
            from .lidar_goal_archive import LidarGoalArchive
            self.archive = LidarGoalArchive()
        except Exception as exc:
            self.archive_error = type(exc).__name__
        try:
            from .motion_archive import MotionArchive
            self.motion_archive = MotionArchive(history=self.history)
            if self.archive is not None:
                self.archive.on_saved = self.motion_archive.note_radar
        except Exception as exc:
            self.archive_error = self.archive_error or type(exc).__name__
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        obstacle_qos = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE,
                                  reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions = [
            node.create_subscription(String, "/g1/navigation/state", lambda msg: self.update("state", msg), qos),
            node.create_subscription(Odometry, "/Odometry_to_base_link", self.update_point_pose, obstacle_qos),
            node.create_subscription(OccupancyGrid, ESDF_TOPIC, self.update_esdf, qos),
            node.create_subscription(PointCloud2, OBSTACLES_TOPIC, self.update_obstacles, obstacle_qos),
            node.create_subscription(OccupancyGrid, LOCAL_GRID_TOPIC, self.update_local_grid, qos),
            # The actuator bridge publishes its own state, independent of the lidar group.
            node.create_subscription(String, "/g1/navigation/bridge_state", self.update_control, qos),
            node.create_subscription(String, "/g1/controller/status", self.update_tracker, 10)]
        self.control_cache = None
        self.tracker_cache = None
        services = ServiceClientGroup(node)
        self.service_call_lock = services.registration_lock
        self.clear_for_arm_client = services.create_client(Trigger, "/g1/navigation/clear_for_arm")
        self.clear_for_arm_request = Trigger.Request
        self.clients = {
            "set_lidar_goal": (services.create_client(SubmitNavigationGoal, "/g1/navigation/submit"), SubmitNavigationGoal),
            "query_lidar_goal": (services.create_client(QueryNavigationGoal, "/g1/navigation/query"), QueryNavigationGoal),
            "manage_lidar_queue": (services.create_client(ManageFusionWaypointQueue, "/g1/navigation/manage_queue"), ManageFusionWaypointQueue),
            "manage_lidar_queue_v2": (services.create_client(ManageFusionWaypointQueue, "/g1/navigation/manage_queue_v2"), ManageFusionWaypointQueue),
            "cancel_lidar_goal": (services.create_client(CancelNavigationGoal, "/g1/navigation/cancel"), CancelNavigationGoal)}
        if ManualStep is not None:
            # Direct moves are served by the actuator bridge, which runs outside
            # the lidar group and keeps working while it restarts.
            self.clients["manual_step"] = (services.create_client(ManualStep, "/g1/control/manual_step"), ManualStep)
        self.clients["query_manual_step"] = (
            services.create_client(QueryNavigationGoal, "/g1/control/query"), QueryNavigationGoal)
        self.clients["cancel_manual_step"] = (
            services.create_client(CancelNavigationGoal, "/g1/control/cancel"), CancelNavigationGoal)

    def update_control(self, msg):
        try:
            value = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(value, dict):
            with self.lock:
                self.control_cache = value
                self.received["control"] = time.monotonic()

    def update_tracker(self, msg):
        try:
            value = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(value, dict):
            with self.lock:
                self.tracker_cache = value

    def clear_for_arm(self, cancelled):
        """Confirm the new empty queue generation has reached the tracker."""
        client = self.clear_for_arm_client
        deadline = time.monotonic() + 2.0
        while not cancelled.is_set() and time.monotonic() < deadline:
            with self.lock:
                control = self.control_cache or {}
                fresh = time.monotonic() - self.received.get("control", 0) < 0.5
            # The outlet reports null until the first direct move, then its last move with an active flag.
            step = control.get("manual_step", {})
            step_idle = step is None or (isinstance(step, dict) and step.get("active") is False)
            if (fresh and control.get("sdk_status_fresh") and control.get("arm_velocity_inhibited")
                    and step_idle and client.service_is_ready()):
                break
            cancelled.wait(0.03)
        else:
            return {"error": "arm_navigation_barrier_unavailable"}
        try:
            with self.service_call_lock:
                if cancelled.is_set():
                    return {"error": "arm_mode_aborted"}
                if time.monotonic() >= deadline:
                    return {"error": "arm_navigation_barrier_unavailable"}
                future = client.call_async(self.clear_for_arm_request())
            while not future.done() and time.monotonic() < deadline and not cancelled.wait(0.02):
                pass
            if not future.done():
                future.cancel()
                return {"error": "arm_navigation_clear_unconfirmed"}
            response = future.result()
            if not response.success:
                return {"error": response.message or "arm_navigation_clear_refused"}
            identity = json.loads(response.message)
            session, generation = identity["session_id"], identity["generation"]
        except (AttributeError, RuntimeError, TypeError, ValueError, KeyError):
            return {"error": "arm_navigation_clear_failed"}
        while not cancelled.is_set() and time.monotonic() < deadline:
            with self.lock:
                tracker = self.tracker_cache or {}
            if (tracker.get("session_id") == session and tracker.get("generation") == generation and
                    tracker.get("has_goal") is False and tracker.get("has_path") is False):
                return {"ok": True, "session_id": session, "generation": generation}
            cancelled.wait(0.02)
        return {"error": "arm_tracker_clear_unconfirmed"}

    def control_status(self):
        """Direct-move outlet state; works whether or not the lidar group is up."""
        with self.lock:
            value = copy.deepcopy(getattr(self, "control_cache", None))
            received = self.received.get("control")
        if value is None or received is None:
            return {"available": False, "reason": "actuator_bridge_not_seen"}
        age = time.monotonic() - received
        fresh = bool(age <= 1.0 and value.get("sdk_status_fresh"))
        enabled = bool(fresh and not value.get("manual_latched") and not value.get("remote_active")
                       and not value.get("sdk_paused") and value.get("control_enabled", True))
        available = bool(enabled and value.get("ready"))
        result = {"available": available, "age_s": round(age, 2), "manual_step": value.get("manual_step"),
                  "controller": outlet_controller(value)}
        if result["controller"] == "sonic":
            walking = value.get("walking_available", True) is True
            available = available and walking
            result.update(boot_id=value.get("boot_id"), motion_epoch=value.get("control_epoch"),
                          shadow=value.get("shadow"), available=available, walking_available=walking,
                          arm_available=enabled and value.get("arm_ready", value.get("ready")) is True)
            if not walking:
                result["scope"] = "stationary_sonic_palm"
        if result["controller"] == "official":
            state = value.get("controller_state")
            walking = bool(fresh and state == "walking")
            available = available and walking
            result["available"] = available
            # ArmsOnly deliberately keeps the velocity outlet's Holding/paused
            # flags. Its separate capability never enables locomotion.
            if "arm_regular_reserved" in value:
                arm_mode = state == "walking" and value["arm_regular_reserved"] is True
            else:
                arm_mode = (state == "arms_only" or
                            (state == "walking" and not value.get("controller_holding")))
            arm_capability = value.get("outlet_arm_sdk_available", state == "walking") is True
            arm_available = bool(fresh and arm_mode and arm_capability
                                 and not value.get("sdk_explicitly_paused", value.get("sdk_paused"))
                                 and not value.get("manual_latched") and not value.get("remote_active")
                                 and value.get("control_enabled", True))
            result["official"] = {"walking": walking, "velocity_available": available,
                                  "arm_sdk_available": arm_available,
                                  "fsm_id": value.get("fsm_id"), "fsm_mode": value.get("fsm_mode")}
            if "arm_mode_phase" in value:
                result["official"].update(arm_mode_phase=value["arm_mode_phase"],
                                          arm_mode_error=value.get("arm_mode_error"),
                                          arm_velocity_inhibited=bool(value.get("arm_velocity_inhibited")))
            if state == "arms_only":
                result["official"]["scope"] = "stationary"
        if not available:
            result["reason"] = ("actuator_bridge_stale" if age > 1.0 else
                                "manual_takeover" if value.get("manual_latched") or value.get("remote_active") else
                                "controller_not_ready" if value.get("controller_holding") else
                                "paused" if value.get("sdk_paused") or not value.get("control_enabled", True) else
                                "sonic_stationary_only" if result.get("walking_available") is False else
                                "sdk_not_ready")
        return result

    def update(self, key, msg):
        if key != "state":
            return
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict):
                return
        except (ValueError, TypeError):
            return
        with self.lock:
            old_session = (self.state_cache or {}).get("map_session_id")
            if old_session and old_session != value.get("map_session_id"):
                # Never combine layers from different localization sessions.
                # Also reject queued/transient old messages delivered later.
                self.layers.clear()
                self.layer_errors.clear()
                self.snapshot_cache = None
                stamps = [value.get(key) for key in ("pose_stamp_ns", "observation_stamp_ns")]
                stamps = [s for s in stamps if isinstance(s, int) and s > 0]
                self.session_floor_ns = min(stamps) if stamps else time.time_ns()
                self.received.pop("esdf", None)
                self.received.pop("obstacles", None)
                self.received.pop("local_grid", None)
            elif not old_session:
                # Transient ESDF may arrive before the first state callback.
                # Bind that startup snapshot once; subsequent resets clear it.
                for layer in self.layers.values():
                    layer["map_session_id"] = value.get("map_session_id")
            self.state_cache = value
            self.received["state"] = time.monotonic()
            self._remember_pose(value)
        self._record_state(value)

    def _remember_pose(self, value):
        """Called under self.lock; keeps who was driving with each pose."""
        history = getattr(self, "pose_history", None)
        pose = value.get("pose") if isinstance(value, dict) else None
        if history is None or not isinstance(pose, dict):
            return
        x, y, yaw = pose.get("x"), pose.get("y"), pose.get("yaw")
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in (x, y, yaw)):
            return
        now = time.time_ns()
        if history and now - history[-1]["t"] < 200000000:
            return
        step = (getattr(self, "control_cache", None) or {}).get("manual_step")
        if isinstance(step, dict) and step.get("active"):
            mode = "direct"
        elif value.get("active_id") and value.get("status") not in ("idle", "paused", "manual"):
            mode = "radar"
        else:
            mode = "idle"
        stamp = value.get("pose_stamp_ns")
        measured_stamp = isinstance(stamp, int) and not isinstance(stamp, bool) and stamp > 0
        history.append({"t": now, "session": value.get("map_session_id"), "x": float(x), "y": float(y),
                        "yaw": float(yaw), "mode": mode,
                        # When the pose was measured; state messages arrive in bursts.
                        "measured_stamp": measured_stamp, "stamp": stamp if measured_stamp else now})

    def localization_jumping(self, session, window_s=3.0, span_s=1.0, max_speed=2.0):
        """The pose of this session moved faster than the robot can walk.

        Localization drifts like this (2-3 m/s for seconds) before the lidar
        group restarts; the tracker then follows a wrong position. Speeds are
        measured over at least ``span_s`` of pose time: pose jitter of a few
        centimetres between closely spaced messages is not a jump. The robot
        itself walks at most about 1.2 m/s.
        """
        history = getattr(self, "pose_history", None)
        if not history:
            return False
        since = time.time_ns() - int(window_s * 1e9)
        with self.lock:
            recent = [s for s in history if s["session"] == session and s["t"] >= since]
        recent.sort(key=lambda sample: sample.get("stamp", sample["t"]))
        for index, a in enumerate(recent):
            for b in recent[index + 1:]:
                dt = (b.get("stamp", b["t"]) - a.get("stamp", a["t"])) / 1e9
                if dt >= span_s:
                    if dt <= 3 * span_s and math.hypot(b["x"] - a["x"], b["y"] - a["y"]) / dt > max_speed:
                        return True
                    break
        return False

    def update_point_pose(self, msg):
        """Keep measured rigid-body odometry to accompany nearby camera frames."""
        stamp = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
        pos, q = msg.pose.pose.position, msg.pose.pose.orientation
        xyz, quat = [pos.x, pos.y, pos.z], [q.w, q.x, q.y, q.z]
        if (msg.header.frame_id != "map" or msg.child_frame_id != "g1_base_link" or stamp <= 0
                or not all(math.isfinite(v) for v in xyz + quat) or abs(sum(v*v for v in quat) - 1) > .001):
            return
        with self.lock:
            session = (self.state_cache or {}).get("map_session_id")
            if not session or stamp < self.session_floor_ns:
                return
            # Bound memory independently of the IMU-rate publication settings
            # and retain several seconds when an individual camera lags.
            if self.point_pose_history:
                last_session, last_stamp = self.point_pose_history[-1][:2]
                if last_session == session and stamp - last_stamp < 25000000:
                    return
            self.point_pose_history.append((session, stamp, xyz, quat))

    def point_pose_at(self, stamp, session):
        """Match to this session and distinguish true rest in XYZ and orientation."""
        with self.lock:
            nearby = [s for s in getattr(self, "point_pose_history", ())
                      if s[0] == session and abs(s[1] - stamp) <= 400000000]
        if not nearby:
            return None
        _, closest, xyz, quat = min(nearby, key=lambda s: abs(s[1] - stamp))
        if abs(closest - stamp) > 150000000:
            return None
        sample_stamps = sorted(s[1] for s in nearby)
        stable = (sample_stamps[-1]-sample_stamps[0] >= 180000000
                  and all(b-a <= 200000000 for a, b in zip(sample_stamps, sample_stamps[1:])))
        norm = math.sqrt(sum(a*a for a in quat))
        movement_m, rotation_rad = 0., 0.
        for _, _, p, q in nearby:
            dot = abs(sum(a*b for a, b in zip(q, quat))) / (math.sqrt(sum(a*a for a in q))*norm)
            movement_m = max(movement_m, math.dist(xyz, p))
            rotation_rad = max(rotation_rad, 2*math.acos(min(1., dot)))
        stable = stable and movement_m <= .012 and rotation_rad <= math.radians(1)
        return {"frame_id": "g1_base_link", "stamp_ns": closest, "xyz_m": xyz,
                "quaternion_wxyz": quat, "stationary": stable,
                "observed_displacement_m": movement_m, "observed_rotation_rad": rotation_rad}

    def pose_at(self, stamp_ns, max_offset_s=1.0):
        """Robot pose nearest to a sensor timestamp, for tagging pictures.

        Pictures give direction; distances come from the radar map, so the
        model needs the pose a picture was taken from. Poses and pictures are
        sampled separately; the nearest pose within a second is close enough.
        """
        if isinstance(stamp_ns, bool) or not isinstance(stamp_ns, int) or stamp_ns <= 0:
            return {"available": False, "reason": "image_stamp_missing"}
        with self.lock:
            samples = list(getattr(self, "pose_history", ()))
            state = copy.deepcopy(self.state_cache)
        latest = (state or {}).get("pose")
        if isinstance(latest, dict) and all(isinstance(latest.get(k), (int, float)) for k in ("x", "y", "yaw")):
            stamp = state.get("pose_stamp_ns")
            measured_stamp = type(stamp) is int and stamp > 0
            samples.append({"stamp": stamp if measured_stamp else time.time_ns(), "measured_stamp": measured_stamp,
                            "session": state.get("map_session_id"), "x": latest["x"], "y": latest["y"],
                            "yaw": latest["yaw"]})
        if not samples:
            return {"available": False, "reason": "no_lidar_pose"}
        best = min(samples, key=lambda s: abs(s.get("stamp", s.get("t", 0)) - stamp_ns))
        offset_ms = (best.get("stamp", best.get("t", 0)) - stamp_ns) / 1e6
        if abs(offset_ms) > max_offset_s * 1000:
            return {"available": False, "reason": "no_pose_near_image_time", "nearest_offset_ms": round(offset_ms)}
        nearby = [s for s in samples if s.get("session") == best.get("session") and s.get("measured_stamp")
                  and abs(s["stamp"] - stamp_ns) <= 400000000]
        stable = (len(nearby) >= 2 and max(s["stamp"] for s in nearby) - min(s["stamp"] for s in nearby) >= 180000000
                  and all(math.hypot(s["x"] - best["x"], s["y"] - best["y"]) <= .012
                          and abs(math.remainder(s["yaw"] - best["yaw"], 2*math.pi)) <= math.radians(1)
                          for s in nearby))
        return {"available": True, "x": round(best["x"], 3), "y": round(best["y"], 3), "yaw": round(best["yaw"], 4),
                "yaw_deg": round(math.degrees(best["yaw"]), 1), "map_session_id": best.get("session"),
                "offset_from_image_ms": round(offset_ms), "measured_stamp": best.get("measured_stamp", False),
                "stationary_at_capture": stable,
                "navigation_reference": self.point_pose_at(stamp_ns, best.get("session"))}

    def history(self, session, since_ns, until_ns):
        with self.lock:
            return [dict(sample) for sample in self.pose_history
                    if sample["session"] == session and since_ns <= sample["t"] <= until_ns]

    def _record_state(self, value):
        """Observe transitions and 1 Hz progress outside the navigation lock."""
        try:
            journal = getattr(getattr(self, "node", None), "decision_journal", None)
            if journal is None:
                return
            stable = {key: value[key] for key in (
                "map_session_id", "control_epoch", "generation", "owner_id", "execution_owner",
                "active_id", "ready", "status", "reason",
                "manual_latched", "remote_active", "remote_fresh", "operator_paused", "sdk_paused",
                "sdk_status_fresh", "bridge_reason",
                "restored", "restore_pending", "restore_count", "restored_from_session")
                if key in value}
            goal_keys = ("id", "goal_id", "request_id", "command_id", "owner_id", "waypoint_id", "status", "reason", "generation",
                         "kind", "x", "y", "yaw", "has_yaw", "controller_reason")
            controller = value.get("controller")
            if isinstance(controller, dict):
                stable["controller"] = {key: controller[key] for key in (
                    "session_id", "generation", "has_goal", "has_path", "mode", "reason")
                    if key in controller}
            queue = value.get("waypoint_queue")
            if isinstance(queue, dict):
                stable["waypoint_queue"] = {key: queue[key] for key in (
                    "revision", "active_id", "active_goal_id", "has_final", "completed") if key in queue}
                for key in ("intermediates", "final_goal"):
                    items = queue.get(key)
                    if isinstance(items, list):
                        stable["waypoint_queue"][key] = [
                            {name: item[name] for name in goal_keys if name in item}
                            for item in items if isinstance(item, dict)]
                    elif isinstance(items, dict):
                        stable["waypoint_queue"][key] = {name: items[name] for name in goal_keys if name in items}
                    else:
                        stable["waypoint_queue"][key] = None
            for key in ("active_goal", "pending_goal", "last_goal"):
                goal = value.get(key)
                stable[key] = {name: goal[name] for name in goal_keys if name in goal} if isinstance(goal, dict) else None
            changed = stable != getattr(self, "_journal_state", None)
            now = time.monotonic()
            if not changed and now - getattr(self, "_journal_sample_at", float("-inf")) < 1.0:
                return
            state = {**stable, **{key: value[key] for key in (
                "pose", "pose_stamp_ns", "observation_stamp_ns", "distances", "health", "controller",
                "manual_step", "session_lineage")
                if key in value}}
            for key in ("active_goal", "pending_goal", "last_goal"):
                if isinstance(value.get(key), dict) and "progress" in value[key]:
                    state[key] = {**stable[key], "progress": value[key]["progress"]}
            self._journal_state = copy.deepcopy(stable)
            self._journal_sample_at = now
            safe_emit(journal, "navigation.state_changed" if changed else "navigation.state_sample",
                      source_topic="/g1/navigation/state", map_session_id=value.get("map_session_id"),
                      state=state)
        except Exception:
            # State caching is authoritative even when recording is unavailable.
            pass

    def _update_layer(self, key, msg, reader):
        with self.lock:
            session = (self.state_cache or {}).get("map_session_id")
        try:
            layer, error = reader(msg), None
        except InvalidFusedMap as exc:
            layer, error = None, exc.code
        with self.lock:
            if session != (self.state_cache or {}).get("map_session_id"):
                return
            if layer is not None and layer["stamp_ns"] < self.session_floor_ns:
                return
            if layer is None:
                self.layers.pop(key, None)
                self.layer_errors[key] = error
            else:
                previous = self.layers.get(key)
                if previous and layer["stamp_ns"] < previous["stamp_ns"]:
                    return
                layer["map_session_id"] = session
                self.layers[key] = layer
                self.layer_errors.pop(key, None)
            self.received[key] = time.monotonic()

    def update_esdf(self, msg):
        self._update_layer("esdf", msg, read_esdf)

    def update_obstacles(self, msg):
        self._update_layer("obstacles", msg, read_obstacles)

    def update_local_grid(self, msg):
        self._update_layer("local_grid", msg, read_local_grid)

    @staticmethod
    def _usable_local_grid(layers, session, now_ns, now_mono, received):
        """The optional local-grid layer, or None; it never makes an observation fail."""
        local = layers.get("local_grid")
        if local is None or not session or local.get("map_session_id") != session:
            return None
        if not 0 <= (now_ns - local["stamp_ns"]) / 1e9 <= LOCAL_GRID_MAX_AGE_S:
            return None
        if now_mono - received.get("local_grid", float("-inf")) > LOCAL_GRID_MAX_AGE_S:
            return None
        return local

    def close(self):
        for name in ("archive", "motion_archive"):
            archive = getattr(self, name, None)
            if archive is not None:
                archive.close()

    def _archive_submission(self, payload, result, submitted_ns, map_session_id, snapshot_factory=None):
        if payload.get("op") == "manual_step":
            motion = getattr(self, "motion_archive", None)
            if motion is not None:
                try:
                    result["motion_archive"] = motion.enqueue_move(
                        payload, result, submitted_ns=submitted_ns, map_session_id=map_session_id,
                        snapshot_factory=snapshot_factory)
                except Exception as exc:
                    result["motion_archive"] = {"status": "error", "error": type(exc).__name__}
            return
        point_write = (payload.get("op") == "set_lidar_goal" or
                       (payload.get("op") in ("manage_lidar_queue", "manage_lidar_queue_v2")
                        and payload.get("operation") in (1, 2, 5)))
        if not point_write or "x" not in payload or "y" not in payload:
            return
        try:
            archive = getattr(self, "archive", None)
            if archive is None:
                result["radar_archive"] = {"status": "error", "error": "archive_unavailable"}
                return
            options = {"submitted_ns": submitted_ns, "map_session_id": map_session_id}
            if snapshot_factory is not None:
                options["snapshot_factory"] = snapshot_factory
            result["radar_archive"] = archive.enqueue(payload, result, **options)
        except Exception as exc:
            result["radar_archive"] = {"status": "error", "error": type(exc).__name__}

    def _archive_status(self, payload, result):
        if payload.get("op") == "query_lidar_goal" and getattr(self, "archive", None) is not None:
            try:
                status = self.archive.lookup(payload.get("goal_id", ""))
                if status is not None:
                    result["radar_archive"] = status
            except Exception as exc:
                result["radar_archive"] = {"status": "error", "error": type(exc).__name__}
        if payload.get("op") == "query_lidar_goal" and getattr(self, "motion_archive", None) is not None:
            try:
                status = self.motion_archive.lookup(payload.get("goal_id", ""))
                if status is not None:
                    result["motion_archive"] = status
            except Exception as exc:
                result["motion_archive"] = {"status": "error", "error": type(exc).__name__}
        return result

    def _freeze_decision_layers(self, payload):
        """Capture immutable inputs at submission; drawing stays on the archive worker.

        Called under self.lock. Parsed grid bytes and point tuples are immutable;
        sharing them avoids copying a large map on the serial motion lane.
        """
        context = payload.get("archive_context")
        if isinstance(context, dict) and context.get("source_snapshot_id") not in (None, ""):
            return None  # Explicit historical evidence must never be substituted.
        if payload.get("op") == "manual_step":
            if getattr(self, "motion_archive", None) is None:
                return None
        else:
            point_write = (payload.get("op") == "set_lidar_goal" or
                           (payload.get("op") in ("manage_lidar_queue", "manage_lidar_queue_v2")
                            and payload.get("operation") in (1, 2, 5)))
            if (not point_write or "x" not in payload or "y" not in payload
                    or getattr(self, "archive", None) is None):
                return None
        frozen = {"state": copy.deepcopy(self.state_cache),
                  "layers": {key: dict(value) for key, value in self.layers.items()},
                  "layer_errors": dict(self.layer_errors), "received": dict(self.received),
                  "captured_ns": time.time_ns(), "captured_monotonic": time.monotonic(),
                  "snapshot_id": uuid.uuid4().hex}
        return lambda: self.observe(True, "fused", _frozen=frozen)

    def observe(self, include_image=False, view="fused", *, _frozen=None):
        if view == "grid" and include_image:
            return {"ok": False, "fresh": False, "error": "source_temporarily_unavailable",
                    "source": "map_grid", "replacement": "map_fused"}
        if view != "fused" or not isinstance(include_image, bool):
            return {"ok": False, "error": "invalid_lidar_view"}
        if _frozen is None:
            with self.lock:
                value = copy.deepcopy(self.state_cache)
                received = self.received.get("state", 0)
                esdf = self.layers.get("esdf")
                obstacles = self.layers.get("obstacles")
                layers = dict(self.layers)
                errors = dict(self.layer_errors)
                layer_received = dict(self.received)
            now_ns, now_mono = time.time_ns(), time.monotonic()
        else:
            # Only the internal decision archive supplies this frozen input.
            # Later pose updates, layer changes and session resets cannot alter it.
            value = _frozen["state"]
            layer_received = _frozen["received"]
            received = layer_received.get("state", 0)
            esdf = _frozen["layers"].get("esdf")
            obstacles = _frozen["layers"].get("obstacles")
            layers = _frozen["layers"]
            errors = _frozen["layer_errors"]
            now_ns, now_mono = _frozen["captured_ns"], _frozen["captured_monotonic"]
        control = self.control_status() if _frozen is None and hasattr(self, "lock") else None
        if value is None:
            result = {"ok": False, "error": "navigation_not_received", "lidar_available": False,
                      "lidar_reason": "lidar_navigation_not_running",
                      "deferred_writes": self._deferred_summary()}
            if control is not None:
                result["control"] = control
            return result
        value["bridge_age_s"] = max(0, now_mono - received)
        value.pop("images", None)
        value["deferred_writes"] = self._deferred_summary()
        stamp = value.get("observation_stamp_ns")
        value["source_age_s"] = max(0.0, (now_ns - stamp) / 1e9) if isinstance(stamp, int) and stamp > 0 else None
        value["fresh"] = (value["bridge_age_s"] <= 3.0 and value["source_age_s"] is not None
                          and value["source_age_s"] <= 3.0)
        value["ok"] = value["bridge_age_s"] <= 3.0
        if not value["ok"]:
            value["error"] = "navigation_state_stale"
        # Can a radar goal start now? A restarting group goes silent, then waits
        # for its first pose before it accepts or restores points.
        if not value["ok"]:
            value.update(lidar_available=False, lidar_reason="lidar_restarting_or_stopped")
        elif value.get("restore_pending"):
            value.update(lidar_available=False, lidar_reason="lidar_restarting")
        elif (value.get("operator_paused") or value.get("manual_latched") or value.get("sdk_paused")
              or value.get("remote_active")):
            value.update(lidar_available=False, lidar_reason="paused_or_takeover")
        elif control and control.get("walking_available") is False:
            value.update(lidar_available=False, lidar_reason="sonic_stationary_only")
        elif not value.get("fresh"):
            value.update(lidar_available=False, lidar_reason="localization_not_ready")
        elif _frozen is None and self.localization_jumping(value.get("map_session_id")):
            value.update(lidar_available=False, lidar_reason="localization_jumping")
        else:
            value["lidar_available"] = True
        if control is not None:
            value["control"] = control
            # The queue mirrors the bridge's report only while it runs; the
            # bridge's own report is the authority for direct moves.
            value["manual_step"] = control.get("manual_step")
        if not include_image:
            return value
        value.update(navigation_state_ok=value["ok"], state_bridge_age_s=value["bridge_age_s"],
                     state_source_age_s=value["source_age_s"], source_grid_topic=ESDF_TOPIC,
                     source_topics=[ESDF_TOPIC, OBSTACLES_TOPIC],
                     source_grid_available=esdf is not None)
        if not value["ok"] or not value["fresh"]:
            value.update(ok=False, fresh=False, error="navigation_state_stale")
            return value
        session = value.get("map_session_id")
        for key, layer in (("esdf", esdf), ("obstacles", obstacles)):
            if layer is None or not session or layer.get("map_session_id") != session:
                value.update(ok=False, fresh=False, error=errors.get(key) or key + "_not_received")
                return value
        ages = {ESDF_TOPIC: (now_ns - esdf["stamp_ns"]) / 1e9,
                OBSTACLES_TOPIC: (now_ns - obstacles["stamp_ns"]) / 1e9}
        stamps = {ESDF_TOPIC: esdf["stamp_ns"], OBSTACLES_TOPIC: obstacles["stamp_ns"]}
        value.update(source_stamps_ns=stamps, source_ages_s=ages,
                     source_skew_s=abs(esdf["stamp_ns"] - obstacles["stamp_ns"]) / 1e9,
                     source_received_ages_s={ESDF_TOPIC: max(0.0, now_mono - layer_received["esdf"]),
                                             OBSTACLES_TOPIC: max(0.0, now_mono - layer_received["obstacles"])},
                     source_age_s=max(ages.values()),
                     observation_stamp_ns=min(stamps.values()), stamp_ns=min(stamps.values()),
                     synchronized=False, esdf_snapshot_reused=ages[ESDF_TOPIC] > 3.0,
                     freshness_basis="live_navigation_and_obstacles; same-session ESDF snapshot updates on map changes")
        # ESDF is event-driven and transient-local: an unchanged full snapshot
        # remains usable. Always expose its real age, never refresh its stamp.
        if any(age < -0.1 for age in ages.values()):
            value.update(ok=False, fresh=False, error="fused_map_future_stamp")
            return value
        if ages[OBSTACLES_TOPIC] > 3.0 or now_mono - layer_received["obstacles"] > 3.0:
            value.update(ok=False, fresh=False, error="dynamic_obstacles_stale")
            return value
        if _frozen is None and hasattr(self, "node") and self.node.count_publishers(ESDF_TOPIC) == 0:
            value.update(ok=False, fresh=False, error="esdf_publisher_unavailable")
            return value
        local = self._usable_local_grid(layers, session, now_ns, now_mono, layer_received)
        encoded, geometry, full_encoded, full_geometry = fused_observation(
            esdf, obstacles, local=local, pose=value.get("pose"), pose_stamp_ns=value.get("pose_stamp_ns"))
        value.pop("error", None)
        value.update(snapshot_id=_frozen["snapshot_id"] if _frozen is not None else uuid.uuid4().hex,
                     rendered_stamp_ns=time.time_ns(),
                     views={"fused": geometry, "fused_full": full_geometry},
                     images={"fused": encoded, "fused_full": full_encoded}, view="fused",
                     mime_type="image/png", sensor="lidar_map", frame_id="map", ok=True, fresh=True,
                     source_grid_stamp_ns=esdf["stamp_ns"], grid_bounds_m=dict(esdf["bounds_m"]),
                     layer_legend=geometry.get("legend", {}))
        if _frozen is not None:
            value.update(captured_stamp_ns=now_ns, archive_only=True,
                         snapshot_origin="bridge_submission")
            return value  # Complete crop/full pair stays inside the archive worker.
        with self.lock:
            if (self.state_cache or {}).get("map_session_id") != session:
                return {"ok": False, "fresh": False, "error": "map_session_changed"}
            self.snapshot_cache = value
        if getattr(self, "archive", None) is not None:
            try:
                self.archive.update_snapshot(value)
            except Exception:
                # Recording is observational and never prevents a live read.
                pass
        result = dict(value)
        result.pop("images")
        result["image_base64"] = encoded
        return result

    # ---- restart gap: hold writes, replay them in order ---------------------------
    def _deferred_summary(self):
        deferred = getattr(self, "deferred", None)
        return deferred.summary() if deferred is not None else None

    def has_deferred(self):
        deferred = getattr(self, "deferred", None)
        return deferred is not None and deferred.has_pending()

    def _recent_state(self, max_age_s):
        """The group reported state within max_age_s: it is restarting, not absent."""
        if not hasattr(self, "lock"):
            return None, False
        with self.lock:
            value = copy.deepcopy(self.state_cache)
            received = self.received.get("state")
        recent = received is not None and time.monotonic() - received <= max_age_s
        return value, recent

    def _observed_session(self):
        """Session the caller last saw; coordinates were computed against it."""
        state, _ = self._recent_state(float("inf"))
        session = (state or {}).get("map_session_id")
        return session if isinstance(session, str) else ""

    def _should_defer(self, op, service_ready):
        # Only a stop is held across a restart, so a restored route cannot start
        # walking after the model stopped it. A new point while the lidar group
        # is down is refused: the robot may move directly meanwhile, and a late
        # replay would send it to a goal computed for another position.
        if op != "cancel_lidar_goal" or getattr(self, "deferred", None) is None:
            return False
        state, recent = self._recent_state(getattr(self, "restart_window_s", 30.0))
        if not recent:
            return False
        if not service_ready:
            return True
        # The queue is back but still waits for its first pose before restoring the
        # previous route; writes applied now would be rejected or race the restore.
        _, fresh = self._recent_state(3.0)
        return bool(fresh and isinstance(state, dict) and state.get("restore_pending"))

    def _replay_ready(self):
        state, fresh = self._recent_state(3.0)
        if not fresh or not isinstance(state, dict) or state.get("restore_pending"):
            return False
        client, _ = self.clients["manage_lidar_queue_v2"]
        return bool(client.wait_for_service(timeout_sec=.2))

    def replay(self):
        """Dispatch held writes in arrival order; call only from the command lane."""
        deferred = getattr(self, "deferred", None)
        if deferred is None:
            return 0
        deferred.expire()
        pending = deferred.pending()
        if not pending or not self._replay_ready():
            return 0
        count = 0
        for entry in pending:
            if entry["status"] != "pending":
                continue
            payload = dict(entry["payload"])
            if not payload.get("map_session_id"):
                payload["map_session_id"] = entry["session"]
            result = self._dispatch(payload)
            recorded = deferred.complete(entry, result)
            journal = getattr(getattr(self, "node", None), "decision_journal", None)
            safe_emit(journal, "navigation.deferred_replayed", op=entry["payload"].get("op"),
                      request_id=entry["key"], original_map_session_id=entry["session"],
                      result={key: recorded.get(key) for key in ("ok", "accepted", "status", "error", "reason")})
            count += 1
        return count

    def request(self, payload):
        op = payload.get("op")
        if op == "lidar_state":
            return self.observe()
        if op == "observe_lidar":
            return self.observe(payload.get("include_image", False), payload.get("view", "fused"))
        if op not in self.clients:
            return {"ok": False, "error": "unknown_navigation_operation"}
        adds_motion = (op in ("manual_step", "set_lidar_goal") or
                       (op in POINT_OPS and payload.get("operation") in (1, 2, 5)))
        if adds_motion and hasattr(self, "lock") and self.control_status().get("walking_available") is False:
            return {"ok": False, "accepted": False, "dispatched": False, "error": "sonic_stationary_only"}
        deferred = getattr(self, "deferred", None)
        if op == "query_lidar_goal" and deferred is not None:
            held = deferred.query(payload.get("goal_id", ""))
            if held is not None:
                return self._archive_status(payload, held)
        client, service = self.clients[op]
        service_ready = bool(client.wait_for_service(timeout_sec=.5))
        if self._should_defer(op, service_ready):
            result = deferred.offer(payload, self._observed_session())
            journal = getattr(getattr(self, "node", None), "decision_journal", None)
            safe_emit(journal, "navigation.write_deferred", op=op, request_id=request_key(payload),
                      map_session_id=result.get("map_session_id"), status=result.get("status"),
                      error=result.get("error"))
            return result
        if not service_ready:
            # No request was sent: callers need not reconcile a nonexistent
            # dispatch. A timeout after call_async remains an unknown outcome.
            unavailable = ("actuator_bridge_unavailable" if op in MANUAL_OPS else
                           "lidar_unavailable" if op in POINT_OPS else "navigation_service_unavailable")
            result = {"ok": False, "error": unavailable, "dispatched": False}
            if op in {"set_lidar_goal", "manage_lidar_queue", "manage_lidar_queue_v2", "manual_step"}:
                result["accepted"] = False
            return result
        if op == "manual_step":
            mismatch = self._controller_mismatch(payload)
            if mismatch is not None:
                return mismatch
        result = self._dispatch(payload)
        if op == "query_lidar_goal" and deferred is not None and isinstance(result, dict):
            metadata = deferred.replay_metadata(payload.get("goal_id", ""))
            if metadata:
                result.update(metadata)
        return result

    def _controller_mismatch(self, payload):
        """A direct move planned for one controller must not run on the other.

        The joystick values of a move encode its speeds with the planning
        controller's deadband and limits. An outlet that does not report its
        output (built before it could) is not second-guessed.
        """
        planned = payload.get("controller")
        if planned not in ("custom", "official", "sonic") or not hasattr(self, "lock"):
            return None
        running = self.control_status().get("controller")
        if running == planned or (planned != "sonic" and running not in ("custom", "official", "sonic")):
            return None
        return {"ok": False, "accepted": False, "dispatched": False, "error": "controller_mismatch",
                "planned_for": planned, "running": running}

    def _dispatch(self, payload):
        """Send one request to the navigation services; the client must be ready."""
        op = payload.get("op")
        client, service = self.clients[op]
        request = service.Request()
        if op == "manage_lidar_queue_v2" and "clear_intermediates" not in request.get_fields_and_field_types():
            return {"ok": False, "accepted": False, "dispatched": False,
                    "error": "navigation_queue_choice_unsupported"}
        submitted_ns = None
        map_session_id = ""
        snapshot_factory = None
        try:
            fields = request.get_fields_and_field_types()
            for name in fields:
                if name in payload:
                    value = payload[name]
                    # rclpy rejects a Python int for float64 fields; JSON clients
                    # routinely send 0 or 2 for 0.0 or 2.0.
                    if fields[name] in ("double", "float") and type(value) is int:
                        value = float(value)
                    if name == "segments" and op == "manual_step":
                        value = self._manual_segments(value)
                    setattr(request, name, value)
            # Identity here describes the image coordinate frame only. It is
            # never an additional motion permit and needs no state RPC.
            if hasattr(self, "lock"):
                with self.lock:
                    source = self.state_cache or self.snapshot_cache or {}
                    map_session_id = source.get("map_session_id", "")
                    try:
                        snapshot_factory = self._freeze_decision_layers(payload)
                    except Exception as exc:
                        # Capture is optional evidence, never a motion permit.
                        capture_error = {"ok": False, "error": "decision_snapshot_capture_failed",
                                         "exception": type(exc).__name__}
                        snapshot_factory = lambda value=capture_error: value
            # Untagged point writes were computed against the session the model
            # last saw; the queue carries them across one automatic restart.
            if (op in WRITE_OPS and "map_session_id" in fields and not payload.get("map_session_id")
                    and isinstance(map_session_id, str) and map_session_id):
                request.map_session_id = map_session_id
            event = threading.Event()
            submitted_ns = time.time_ns()
            with self.service_call_lock:
                future = client.call_async(request)
            future.add_done_callback(lambda _: event.set())
            if not event.wait(3.0):
                result = {"ok": False, "error": "navigation_service_timeout"}
            else:
                response = future.result()
                result = json.loads(response.result_json)
                if hasattr(response, "accepted"):
                    result["accepted"] = bool(response.accepted)
                if hasattr(response, "cancelled"):
                    result["cancelled"] = bool(response.cancelled)
        except Exception as exc:
            result = {"ok": False, "error": type(exc).__name__ + ": " + str(exc)}
            if submitted_ns is None:
                # Raised while building the request: nothing reached the robot.
                result.update(accepted=False, dispatched=False)
        if submitted_ns is not None:
            if op == "manual_step":
                self._predict_manual_end(payload, result)
            elif op in POINT_OPS and "x" in payload and "y" in payload and result.get("accepted") is True:
                self._relative_now(payload, result)
            self._archive_submission(payload, result, submitted_ns, map_session_id, snapshot_factory)
        return self._archive_status(payload, result)

    def _manual_segments(self, values):
        segment_type = getattr(self, "manual_segment_type", None)
        if segment_type is None:
            raise TypeError("ManualSegment interface unavailable; rebuild plan_interfaces")
        segments = []
        for value in values:
            segment = segment_type()
            keys = (("forward_m", "left_m", "turn_rad", "speed_m_s", "turn_speed_rad_s")
                    if "turn_rad" in value else ("lx", "ly", "rx", "duration_s"))
            if any(not hasattr(segment, key) for key in keys):
                raise TypeError("SONIC ManualSegment interface unavailable; rebuild plan_interfaces")
            for key in keys:
                setattr(segment, key, float(value[key]))
            segments.append(segment)
        return segments

    def _relative_now(self, payload, result):
        """Where the point lies from the robot's pose at dispatch.

        The model computed the point from a pose it read seconds earlier; at
        about 1 m/s the robot has moved on, and a nearby correction can already
        be behind it. The receipt states that plainly.
        """
        if not isinstance(result, dict) or not hasattr(self, "lock"):
            return
        with self.lock:
            state = copy.deepcopy(self.state_cache)
            received = self.received.get("state")
        pose = (state or {}).get("pose")
        if (received is None or time.monotonic() - received > 1.0 or not isinstance(pose, dict)
                or not all(isinstance(pose.get(k), (int, float)) and not isinstance(pose.get(k), bool)
                           for k in ("x", "y", "yaw"))):
            result["relative_now"] = {"available": False, "reason": "no_current_pose"}
            return
        try:
            dx, dy = float(payload["x"]) - pose["x"], float(payload["y"]) - pose["y"]
        except (TypeError, ValueError):
            return
        c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
        forward, left = c * dx + s * dy, -s * dx + c * dy
        result["relative_now"] = {"available": True, "forward_m": round(forward, 2), "left_m": round(left, 2),
                                  "distance_m": round(math.hypot(dx, dy), 2),
                                  "bearing_deg": round(math.degrees(math.atan2(left, forward)), 1),
                                  "behind": forward < 0}
        result["dispatch_pose"] = {"x": round(pose["x"], 3), "y": round(pose["y"], 3),
                                   "yaw_deg": round(math.degrees(pose["yaw"]), 1),
                                   "map_session_id": state.get("map_session_id")}

    def _predict_manual_end(self, payload, result):
        """Map pose the planned amounts lead to, from the pose at submission."""
        plan = payload.get("plan")
        if not isinstance(plan, dict) or not isinstance(result, dict) or not hasattr(self, "lock"):
            return
        with self.lock:
            pose = copy.deepcopy((self.state_cache or {}).get("pose"))
            received = self.received.get("state")
        if received is None or time.monotonic() - received > 1.0:
            return  # Lidar down or restarting: no current map pose to predict from.
        try:
            from .motion_plan import predict_path
            end = predict_path(pose, plan.get("segments", []), samples_per_segment=8)["end"]
            result["start_pose"] = {"x": round(pose["x"], 3), "y": round(pose["y"], 3),
                                    "yaw_deg": round(math.degrees(pose["yaw"]), 1),
                                    "map_session_id": (self.state_cache or {}).get("map_session_id")}
            result["predicted_end"] = {"x": round(end["x"], 3), "y": round(end["y"], 3),
                                       "yaw_deg": round(math.degrees(end["yaw"]), 1)}
        except (TypeError, KeyError, ValueError):
            return
