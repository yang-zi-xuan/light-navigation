"""ROS Foxy side of the lidar RPC bridge (Python 3.8 compatible)."""
import copy
import json
import threading
import time
import uuid

from .lidar_grid import GRID_TOPIC, InvalidGrid, grid_picture, read_grid, robot_pixel


class LidarRosBridge:
    def __init__(self, node):
        from std_msgs.msg import String
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
        from plan_interfaces.srv import (SubmitNavigationGoal, QueryNavigationGoal,
                                         CancelNavigationGoal, ManageFusionWaypointQueue)
        self.node = node
        self.lock = threading.Lock()
        self.state_cache = None
        self.snapshot_cache = None
        self.grid_cache = None
        self.grid_error = None
        self.grid_session_id = None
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
        self.subscriptions = [
            node.create_subscription(String, "/g1/navigation/state", lambda msg: self.update("state", msg), qos),
            node.create_subscription(OccupancyGrid, GRID_TOPIC, self.update_grid, qos_profile_sensor_data)]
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
            if old_session != value.get("map_session_id"):
                # A newly received grid must bind to the new coordinate frame.
                self.grid_cache = self.snapshot_cache = None
                self.grid_session_id = None
                self.grid_error = None
                self.received.pop("grid", None)
            self.state_cache = value
            self.received["state"] = time.monotonic()

    def update_grid(self, msg):
        with self.lock:
            session = (self.state_cache or {}).get("map_session_id")
        if not isinstance(session, str) or not session:
            return
        try:
            grid, error = read_grid(msg), None
        except InvalidGrid as exc:
            grid, error = None, exc.code
        with self.lock:
            if session != (self.state_cache or {}).get("map_session_id"):
                return
            # Replace the entire published window, including valid all-unknown
            # or empty-obstacle frames; do not preserve cells from older grids.
            self.grid_cache, self.grid_error = grid, error
            self.grid_session_id = session
            self.received["grid"] = time.monotonic()

    def close(self):
        archive = getattr(self, "archive", None)
        if archive is not None:
            archive.close()

    def _archive_submission(self, payload, result, submitted_ns, map_session_id):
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
            result["radar_archive"] = archive.enqueue(
                payload, result, submitted_ns=submitted_ns, map_session_id=map_session_id)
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

    def observe(self, include_image=False, view="grid"):
        if view != "grid" or not isinstance(include_image, bool):
            return {"ok": False, "error": "invalid_lidar_view"}
        with self.lock:
            value = copy.deepcopy(self.state_cache)
            received = self.received.get("state", 0)
            grid = getattr(self, "grid_cache", None)
            grid_error = getattr(self, "grid_error", None)
            grid_session = getattr(self, "grid_session_id", None)
            grid_received = self.received.get("grid", 0)
        if value is None:
            return {"ok": False, "error": "navigation_not_received"}
        value["bridge_age_s"] = max(0, time.monotonic() - received)
        value.pop("images", None)
        stamp = value.get("observation_stamp_ns")
        value["source_age_s"] = max(0.0, (time.time_ns() - stamp) / 1e9) if isinstance(stamp, int) and stamp > 0 else None
        value["fresh"] = (value["bridge_age_s"] <= 3.0 and value["source_age_s"] is not None
                          and value["source_age_s"] <= 3.0)
        value["ok"] = value["bridge_age_s"] <= 3.0
        if not value["ok"]:
            value["error"] = "navigation_state_stale"
        if not include_image:
            return value
        value.update(navigation_state_ok=value["ok"], state_bridge_age_s=value["bridge_age_s"],
                     state_source_age_s=value["source_age_s"], source_grid_topic=GRID_TOPIC,
                     source_grid_available=grid is not None)
        if grid is None or grid_session != value.get("map_session_id"):
            value.update(ok=False, fresh=False, error=grid_error or "local_grid_not_received")
            return value
        value["bridge_age_s"] = max(0.0, time.monotonic() - grid_received)
        raw_age = (time.time_ns() - grid["stamp_ns"]) / 1e9
        value.update(source_age_s=max(0.0, raw_age),
                     observation_stamp_ns=grid["stamp_ns"], stamp_ns=grid["stamp_ns"],
                     ok=value["bridge_age_s"] <= 3.0,
                     fresh=value["bridge_age_s"] <= 3.0 and -0.1 <= raw_age <= 3.0)
        if not value["ok"]:
            value["error"] = "local_grid_stale"
            return value
        encoded, geometry = grid_picture(grid)
        geometry["robot_pixel"] = robot_pixel(value.get("pose"), geometry)
        value.pop("error", None)
        value.update(snapshot_id=uuid.uuid4().hex, rendered_stamp_ns=time.time_ns(),
                     views={"grid": geometry}, images={"grid": encoded}, view="grid",
                     mime_type="image/png", sensor="lidar_map", frame_id="map",
                     source_grid_stamp_ns=grid["stamp_ns"], grid_bounds_m=dict(grid["bounds_m"]))
        with self.lock:
            if (self.state_cache or {}).get("map_session_id") != grid_session:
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
            return self.observe(payload.get("include_image", False), payload.get("view", "grid"))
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
            self._archive_submission(payload, result, submitted_ns, map_session_id)
        return self._archive_status(payload, result)
