"""ROS Foxy side of the lidar RPC bridge (Python 3.8 compatible)."""
import copy
import json
import threading
import time
import uuid

from .decision_journal import safe_emit
from .lidar_fused import (ESDF_TOPIC, OBSTACLES_TOPIC, InvalidFusedMap,
                          fused_observation, read_esdf, read_obstacles)


class LidarRosBridge:
    def __init__(self, node):
        from std_msgs.msg import String
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import PointCloud2
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from plan_interfaces.srv import (SubmitNavigationGoal, QueryNavigationGoal,
                                         CancelNavigationGoal, ManageFusionWaypointQueue)
        self.node = node
        self.lock = threading.Lock()
        self.state_cache = None
        self.snapshot_cache = None
        self.layers = {}
        self.layer_errors = {}
        self.session_floor_ns = 0
        self.received = {}
        # Recording is observational only. Its worker outlives individual CLI
        # calls and never occupies the serial ROS command lane while drawing.
        self.archive = None
        self.archive_error = None
        try:
            from .lidar_goal_archive import LidarGoalArchive
            self.archive = LidarGoalArchive()
        except Exception as exc:
            self.archive_error = type(exc).__name__
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        obstacle_qos = QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE,
                                  reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscriptions = [
            node.create_subscription(String, "/g1/navigation/state", lambda msg: self.update("state", msg), qos),
            node.create_subscription(OccupancyGrid, ESDF_TOPIC, self.update_esdf, qos),
            node.create_subscription(PointCloud2, OBSTACLES_TOPIC, self.update_obstacles, obstacle_qos)]
        self.clients = {
            "set_lidar_goal": (node.create_client(SubmitNavigationGoal, "/g1/navigation/submit"), SubmitNavigationGoal),
            "query_lidar_goal": (node.create_client(QueryNavigationGoal, "/g1/navigation/query"), QueryNavigationGoal),
            "manage_lidar_queue": (node.create_client(ManageFusionWaypointQueue, "/g1/navigation/manage_queue"), ManageFusionWaypointQueue),
            "manage_lidar_queue_v2": (node.create_client(ManageFusionWaypointQueue, "/g1/navigation/manage_queue_v2"), ManageFusionWaypointQueue),
            "cancel_lidar_goal": (node.create_client(CancelNavigationGoal, "/g1/navigation/cancel"), CancelNavigationGoal)}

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
            elif not old_session:
                # Transient ESDF may arrive before the first state callback.
                # Bind that startup snapshot once; subsequent resets clear it.
                for layer in self.layers.values():
                    layer["map_session_id"] = value.get("map_session_id")
            self.state_cache = value
            self.received["state"] = time.monotonic()
        self._record_state(value)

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
                "sdk_status_fresh", "bridge_reason")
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
                "pose", "pose_stamp_ns", "observation_stamp_ns", "distances", "health", "controller")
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

    def close(self):
        archive = getattr(self, "archive", None)
        if archive is not None:
            archive.close()

    def _archive_submission(self, payload, result, submitted_ns, map_session_id, snapshot_factory=None):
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
        return result

    def _freeze_decision_layers(self, payload):
        """Capture immutable inputs at submission; drawing stays on the archive worker.

        Called under self.lock. Parsed grid bytes and point tuples are immutable;
        sharing them avoids copying a large map on the serial motion lane.
        """
        context = payload.get("archive_context")
        if isinstance(context, dict) and context.get("source_snapshot_id") not in (None, ""):
            return None  # Explicit historical evidence must never be substituted.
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
            errors = _frozen["layer_errors"]
            now_ns, now_mono = _frozen["captured_ns"], _frozen["captured_monotonic"]
        if value is None:
            return {"ok": False, "error": "navigation_not_received"}
        value["bridge_age_s"] = max(0, now_mono - received)
        value.pop("images", None)
        stamp = value.get("observation_stamp_ns")
        value["source_age_s"] = max(0.0, (now_ns - stamp) / 1e9) if isinstance(stamp, int) and stamp > 0 else None
        value["fresh"] = (value["bridge_age_s"] <= 3.0 and value["source_age_s"] is not None
                          and value["source_age_s"] <= 3.0)
        value["ok"] = value["bridge_age_s"] <= 3.0
        if not value["ok"]:
            value["error"] = "navigation_state_stale"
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
        encoded, geometry, full_encoded, full_geometry = fused_observation(
            esdf, obstacles, pose=value.get("pose"), pose_stamp_ns=value.get("pose_stamp_ns"))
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

    def request(self, payload):
        op = payload.get("op")
        if op == "lidar_state":
            return self.observe()
        if op == "observe_lidar":
            return self.observe(payload.get("include_image", False), payload.get("view", "fused"))
        if op not in self.clients:
            return {"ok": False, "error": "unknown_navigation_operation"}
        client, service = self.clients[op]
        if not client.wait_for_service(timeout_sec=.5):
            # No request was sent: callers need not reconcile a nonexistent
            # dispatch. A timeout after call_async remains an unknown outcome.
            result = {"ok": False, "error": "navigation_service_unavailable", "dispatched": False}
            if op in {"set_lidar_goal", "manage_lidar_queue", "manage_lidar_queue_v2"}:
                result["accepted"] = False
            return result
        request = service.Request()
        if op == "manage_lidar_queue_v2" and "clear_intermediates" not in request.get_fields_and_field_types():
            return {"ok": False, "accepted": False, "dispatched": False,
                    "error": "navigation_queue_choice_unsupported"}
        submitted_ns = None
        map_session_id = ""
        snapshot_factory = None
        try:
            for name in request.get_fields_and_field_types():
                if name in payload:
                    setattr(request, name, payload[name])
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
            event = threading.Event()
            submitted_ns = time.time_ns()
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
        if submitted_ns is not None:
            self._archive_submission(payload, result, submitted_ns, map_session_id, snapshot_factory)
        return self._archive_status(payload, result)
