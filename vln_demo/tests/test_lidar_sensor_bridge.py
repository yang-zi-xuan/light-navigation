"""No hardware publisher exists in the fusion sensor bridge."""
import ast
import copy
from pathlib import Path
from concurrent.futures import Future
import json
import math
import os
import re
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from agent_harness import ros_subscribers as sensors
from agent_harness.lidar_deferred import DeferredWrites
from agent_harness.lidar_ros import LidarRosBridge


class FakeNode:
    def __init__(self, *args):
        self.subscribed = []
        self.subscription_qos = {}
    def create_subscription(self, *args):
        self.subscribed.append(args[1])
        self.subscription_qos[args[1]] = args[3]
        return object()
    def create_publisher(self, *args):
        raise AssertionError("Fusion sensor bridge must not create any command publisher")


class LidarSensorBridgeTests(unittest.TestCase):
    def test_arm_clear_accepts_only_explicit_idle_direct_motion_reports(self):
        identity = {"session_id": "queue-session", "generation": 4}
        for report, idle in (({"manual_step": None}, True),
                             ({"manual_step": {"active": False}}, True),
                             ({"manual_step": {"active": True}}, False),
                             ({}, False), ({"manual_step": {}}, False),
                             ({"manual_step": {"active": 0}}, False),
                             ({"manual_step": "idle"}, False)):
            with self.subTest(report=report):
                bridge = object.__new__(LidarRosBridge)
                bridge.lock = threading.Lock()
                bridge.service_call_lock = threading.Lock()
                bridge.received = {"control": time.monotonic()}
                bridge.control_cache = {"sdk_status_fresh": True, "sdk_paused": True,
                                        "arm_velocity_inhibited": True, **report}
                bridge.tracker_cache = dict(identity, has_goal=False, has_path=False)
                bridge.clear_for_arm_request = object
                client = bridge.clear_for_arm_client = Mock()
                client.service_is_ready.return_value = True
                reply = Future()
                reply.set_result(SimpleNamespace(success=True, message=json.dumps(identity)))
                client.call_async.return_value = reply
                cancelled = threading.Event()
                # End the attempt once it would have to wait for another control report.
                with patch.object(cancelled, "wait", side_effect=lambda _: cancelled.set()):
                    result = bridge.clear_for_arm(cancelled)
                if idle:
                    client.call_async.assert_called_once()
                    self.assertEqual(result, dict(identity, ok=True))
                else:
                    client.call_async.assert_not_called()
                    self.assertFalse(result.get("ok"))

    def test_unavailable_service_is_definitively_unsent(self):
        bridge = object.__new__(LidarRosBridge)
        client = Mock()
        client.wait_for_service.return_value = False
        bridge.clients = {op: (client, Mock()) for op in (
            "set_lidar_goal", "manage_lidar_queue", "manage_lidar_queue_v2")}
        for op in bridge.clients:
            result = bridge.request({"op": op})
            self.assertFalse(result["accepted"])
            self.assertFalse(result["dispatched"])
        client.call_async.assert_not_called()

    def control(self, **state):
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        bridge.control_cache = {"sdk_status_fresh": True, "ready": True, "manual_latched": False,
                                "remote_active": False, "sdk_paused": False, "control_enabled": True,
                                "controller_state": "walking",
                                "manual_step": None, **state}
        bridge.received = {"control": time.monotonic()}
        return bridge.control_status()

    def test_control_status_names_the_controller_the_outlet_drives(self):
        custom = self.control(sink="stick", controller_holding=False, fsm_id=0, fsm_mode=0)
        self.assertTrue(custom["available"])
        self.assertEqual(custom["controller"], "custom")
        self.assertNotIn("official", custom)
        official = self.control(sink="loco", controller_holding=False, fsm_id=500, fsm_mode=0)
        self.assertTrue(official["available"])
        self.assertEqual(official["controller"], "official")
        self.assertEqual(official["official"], {"walking": True, "velocity_available": True,
                                              "arm_sdk_available": True, "fsm_id": 500, "fsm_mode": 0})
        # An outlet built before the sink was reported.
        self.assertEqual(self.control()["controller"], "unknown")

    def test_sonic_standing_arm_and_walking_capabilities_are_independent(self):
        settings = {"sink": "sonic", "ready": False, "arm_ready": True, "walking_available": False}
        result = self.control(**settings)
        self.assertFalse(result["available"])
        self.assertTrue(result["arm_available"])
        self.assertEqual(result["scope"], "stationary_sonic_palm")
        self.assertEqual(result["reason"], "sonic_stationary_only")
        for flag in ({"remote_active": True}, {"sdk_paused": True}, {"sdk_status_fresh": False}):
            self.assertFalse(self.control(**settings, **flag)["arm_available"])
        legacy = self.control(sink="sonic", ready=True)
        self.assertTrue(legacy["available"])
        self.assertTrue(legacy["arm_available"])

    def test_a_controller_that_cannot_walk_is_the_reported_reason(self):
        held = self.control(sink="loco", controller_holding=True, sdk_paused=True, ready=False,
                            controller_state="not_walking", fsm_id=1, fsm_mode=0)
        self.assertFalse(held["available"])
        self.assertEqual(held["reason"], "controller_not_ready")
        self.assertEqual(held["official"], {"walking": False, "velocity_available": False,
                                          "arm_sdk_available": False, "fsm_id": 1, "fsm_mode": 0})
        paused = self.control(sink="loco", controller_holding=False, sdk_paused=True, ready=False)
        self.assertEqual(paused["reason"], "paused")
        taken = self.control(sink="loco", controller_holding=True, sdk_paused=True, manual_latched=True)
        self.assertEqual(taken["reason"], "manual_takeover")

    def test_stationary_arm_capability_does_not_enable_velocity_or_override_operator(self):
        arm_only = dict(sink="loco", controller_state="arms_only", controller_holding=True,
                        sdk_paused=True, sdk_explicitly_paused=False, ready=False,
                        outlet_arm_sdk_available=True, fsm_id=802, fsm_mode=0)
        result = self.control(**arm_only)
        self.assertFalse(result["available"])
        self.assertEqual(result["official"], {"walking": False, "velocity_available": False,
            "arm_sdk_available": True, "scope": "stationary", "fsm_id": 802, "fsm_mode": 0})
        for blocked in ({"manual_latched": True}, {"remote_active": True},
                        {"sdk_explicitly_paused": True}, {"control_enabled": False},
                        {"sdk_status_fresh": False}, {"outlet_arm_sdk_available": False}):
            with self.subTest(blocked=blocked):
                status = self.control(**{**arm_only, **blocked})
                self.assertFalse(status["available"])
                self.assertFalse(status["official"]["arm_sdk_available"])
        old_status = dict(arm_only)
        old_status.pop("sdk_explicitly_paused")
        self.assertFalse(self.control(**old_status)["official"]["arm_sdk_available"])
        unknown_capability = dict(arm_only)
        unknown_capability.pop("outlet_arm_sdk_available")
        self.assertFalse(self.control(**unknown_capability)["official"]["arm_sdk_available"])

    def test_fresh_controller_state_is_required_instead_of_not_holding(self):
        unknown = self.control(sink="loco", controller_state=None, controller_holding=False)
        self.assertFalse(unknown["available"])
        self.assertFalse(unknown["official"]["walking"])
        self.assertFalse(unknown["official"]["arm_sdk_available"])
        stale_sdk = self.control(sink="loco", controller_state="walking", sdk_status_fresh=False)
        self.assertFalse(stale_sdk["official"]["walking"])
        self.assertFalse(stale_sdk["official"]["velocity_available"])
        self.assertFalse(stale_sdk["official"]["arm_sdk_available"])
        held = self.control(sink="loco", controller_holding=True, sdk_paused=True,
                            sdk_explicitly_paused=False, outlet_arm_sdk_available=True)
        self.assertTrue(held["official"]["walking"])
        self.assertFalse(held["official"]["arm_sdk_available"])
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        bridge.control_cache = {"sink": "loco", "controller_state": "arms_only",
            "sdk_status_fresh": True, "outlet_arm_sdk_available": True, "sdk_explicitly_paused": False}
        bridge.received = {"control": time.monotonic() - 2}
        status = bridge.control_status()
        self.assertEqual(status["reason"], "actuator_bridge_stale")
        self.assertFalse(status["official"]["arm_sdk_available"])

    def test_a_direct_move_planned_for_the_other_controller_is_never_sent(self):
        def bridge_for(sink):
            bridge = object.__new__(LidarRosBridge)
            bridge.lock = threading.Lock()
            bridge.control_cache = {"sdk_status_fresh": True, "ready": True, "manual_step": None}
            if sink:
                bridge.control_cache["sink"] = sink
            bridge.received = {"control": time.monotonic()}
            client = Mock()
            client.wait_for_service.return_value = True
            bridge.clients = {"manual_step": (client, Mock())}
            bridge._dispatch = Mock(return_value={"ok": True, "accepted": True})
            return bridge

        refused = bridge_for("loco")
        result = refused.request({"op": "manual_step", "controller": "custom"})
        self.assertEqual((result["error"], result["planned_for"], result["running"]),
                         ("controller_mismatch", "custom", "official"))
        self.assertFalse(result["accepted"])
        self.assertFalse(result["dispatched"])
        refused._dispatch.assert_not_called()
        for sink, planned in (("loco", "official"), ("stick", "custom"),
                              ("stick", None),   # a caller that names no controller
                              (None, "official")):   # an outlet built before it reported its output
            with self.subTest(sink=sink, planned=planned):
                bridge = bridge_for(sink)
                payload = {"op": "manual_step"}
                if planned:
                    payload["controller"] = planned
                self.assertTrue(bridge.request(payload)["accepted"])
                bridge._dispatch.assert_called_once()

    def test_choice_protocol_rejects_an_old_generated_service_type_before_dispatch(self):
        bridge = object.__new__(LidarRosBridge)
        client = Mock()
        client.wait_for_service.return_value = True

        class OldRequest:
            operation = 0

            def get_fields_and_field_types(self):
                return {'operation': 'uint8'}

        bridge.clients = {'manage_lidar_queue_v2': (client, SimpleNamespace(Request=OldRequest))}
        result = bridge.request({'op': 'manage_lidar_queue_v2', 'operation': 2,
                                 'clear_intermediates': False})
        self.assertEqual(result['error'], 'navigation_queue_choice_unsupported')
        self.assertFalse(result['accepted'])
        self.assertFalse(result['dispatched'])
        client.call_async.assert_not_called()

    def test_fusion_does_not_create_claim_or_release_direct_stick(self):
        # When ROS is installed RosSensorNode already inherits Node; use a
        # mocked Node initializer/methods. Without ROS a pure fake supplies it.
        if sensors.ROS_AVAILABLE:
            self.skipTest("Pure Python fake is for the no-ROS environment")
        class OfflineNode(sensors.RosSensorNode, FakeNode):
            pass
        with patch.dict(os.environ, {"VLN_MOTION_BACKEND": "lidar"}), patch.object(sensors, "ROS_AVAILABLE", True), patch.object(sensors, "RgbZmqSubscriber", return_value=Mock()), \
                patch.object(sensors, "QoSProfile", side_effect=lambda **kwargs: SimpleNamespace(**kwargs)), \
                patch.object(sensors, "HistoryPolicy", SimpleNamespace(KEEP_LAST="keep_last")), \
                patch.object(sensors, "ReliabilityPolicy", SimpleNamespace(RELIABLE="reliable", BEST_EFFORT="best_effort")):
            node = OfflineNode("cloud", "imu", "remote")
            for topic in (node.phone_topic, node.phone_image_hd_topic):
                qos = node.subscription_qos[topic]
                self.assertEqual((qos.history, qos.depth, qos.reliability), ("keep_last", 1, "best_effort"))
            reliable_image_topics = {node.pocket3_image_topic, node.pocket3_image_hd_topic}
            for topic in reliable_image_topics:
                qos = node.subscription_qos[topic]
                self.assertEqual((qos.history, qos.depth, qos.reliability), ("keep_last", 1, "reliable"))
            for topic in ("cloud", "imu", node.color_topic, node.phone_gps_topic):
                self.assertIs(node.subscription_qos[topic], sensors.qos_profile_sensor_data)
            self.assertIsNone(node._gate)
            self.assertIsNone(node._stick_lock_fd)
            self.assertNotIn("/vln/command", node.subscribed)
            self.assertEqual(node.apply_vln({})["error"], "direct_control_disabled")
            self.assertEqual(node.stop_vln()["error"], "direct_control_disabled")
            node.shutdown_gate()

    def test_ros_client_service_names_match_actual_manager_services(self):
        root = Path(__file__).resolve().parents[2]
        adapter = root / "lidar_navigation/src/g1_navigation/navigation_bridge/include/navigation_bridge/codex_queue_adapter.hpp"
        actuator = root / "lidar_navigation/src/g1_navigation/navigation_bridge/src/navigation_bridge_node.cpp"
        def service_names(source, function):
            tree = ast.parse(source)
            return {node.args[1].value for node in ast.walk(tree)
                    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and node.func.attr == function and len(node.args) > 1
                    and isinstance(node.args[1], ast.Constant) and isinstance(node.args[1].value, str)}
        clients = service_names(Path(__import__("agent_harness.lidar_ros", fromlist=["x"]).__file__).read_text(encoding="utf8"), "create_client")
        lidar = {"/g1/navigation/submit", "/g1/navigation/query", "/g1/navigation/cancel",
                 "/g1/navigation/manage_queue", "/g1/navigation/manage_queue_v2",
                 "/g1/navigation/clear_for_arm"}
        # Direct moves are served by the actuator bridge, outside the lidar group.
        control = {"/g1/control/manual_step", "/g1/control/query", "/g1/control/cancel"}
        self.assertEqual(clients, lidar | control)
        if adapter.exists():
            # The native C++ queue adapter is the only process serving these names.
            served = set(re.findall(r'create_service<[^>]*>\("(/g1/navigation/[^"]+)"', adapter.read_text(encoding="utf8")))
            self.assertLessEqual(lidar, served)
            self.assertNotIn("/g1/navigation/manual_step", served)
        if actuator.exists():
            served = set(re.findall(r'create_service<[^>]*>\("(/g1/control/[^"]+)"', actuator.read_text(encoding="utf8")))
            self.assertLessEqual(control, served)

    def jump_bridge(self, samples):
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        now = time.time_ns()
        base = now - int(samples[-1][0] * 1e9) - 1
        bridge.pose_history = [{"t": base + int(t * 1e9), "stamp": base + int(t * 1e9), "session": "s",
                                "x": x, "y": y, "yaw": 0.0, "mode": "radar"} for t, x, y in samples]
        return bridge

    def test_pose_jitter_in_message_bursts_is_not_a_localization_jump(self):
        # Walking at 1 m/s, sampled every 0.2 s, with 0.1 m jitter on messages
        # 30-60 ms apart: closely spaced pairs look like 2-3 m/s.
        samples, x = [], 0.0
        for index in range(15):
            x += 0.2
            samples.append((index * 0.2, x, 0.0))
            samples.append((index * 0.2 + 0.04, x + 0.1, 0.0))
        self.assertFalse(self.jump_bridge(samples).localization_jumping("s"))

    def test_sustained_drift_faster_than_walking_is_a_localization_jump(self):
        # Before the 18:26 restart the pose ran away at about 2.5-3 m/s.
        samples = [(index * 0.2, index * 0.2 * 2.6, 0.0) for index in range(12)]
        bridge = self.jump_bridge(samples)
        self.assertTrue(bridge.localization_jumping("s"))
        self.assertFalse(bridge.localization_jumping("other-session"))

    def test_full_odometry_on_camera_frames_matches_session_time_and_motion(self):
        from agent_harness.ros_sensor_bridge import with_robot_pose
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        now = time.time_ns()
        bridge.state_cache = {"map_session_id": "s", "pose_stamp_ns": now,
                              "pose": {"x": 0., "y": 0., "yaw": 0.}}
        xyz, quat = [0., 0., 0.], [1., 0., 0., 0.]
        bridge.point_pose_history = [("s", now + ms * 1_000_000, xyz, quat) for ms in (-280, -180, -80, 20)]
        frame = with_robot_pose({"ok": True, "stamp_ns": now}, bridge)
        odom = frame["robot_pose"]["navigation_reference"]
        self.assertEqual((odom["xyz_m"], odom["quaternion_wxyz"]), (xyz, quat))
        self.assertEqual(odom["stamp_ns"], now + 20_000_000)
        self.assertTrue(odom["stationary"])
        self.assertIsNone(bridge.point_pose_at(now, "other-map"))
        self.assertIsNone(bridge.point_pose_at(now + 1_000_000_000, "s"))
        first_stamp = bridge.point_pose_history[0][1]
        bridge.point_pose_history[0] = ("s", first_stamp, [0., 0., .04], quat)
        self.assertFalse(bridge.point_pose_at(now, "s")["stationary"])
        bridge.point_pose_history[0] = ("s", first_stamp, xyz, [math.cos(.03), 0., math.sin(.03), 0.])
        self.assertFalse(bridge.point_pose_at(now, "s")["stationary"])

    def test_pictures_are_tagged_with_the_pose_and_heading_they_were_taken_from(self):
        from agent_harness.ros_sensor_bridge import with_robot_pose
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        now = time.time_ns()
        bridge.pose_history = [{"t": now - 3000000000, "stamp": now - 3000000000, "session": "s", "x": 0.0, "y": 0.0, "yaw": 0.0, "mode": "radar"},
                               {"t": now - 1000000000, "stamp": now - 1000000000, "session": "s", "x": 2.0, "y": 0.0, "yaw": math.pi / 2, "mode": "radar"}]
        bridge.state_cache = {"map_session_id": "s", "pose": {"x": 3.0, "y": 0.0, "yaw": math.pi},
                              "pose_stamp_ns": now}
        bridge.received = {"state": time.monotonic()}
        nearest = bridge.pose_at(now - 1100000000)
        self.assertTrue(nearest["available"])
        self.assertEqual((nearest["x"], nearest["yaw_deg"], nearest["offset_from_image_ms"]), (2.0, 90.0, 100))
        self.assertEqual(bridge.pose_at(now)["x"], 3.0, "the latest state pose counts too")
        self.assertFalse(bridge.pose_at(now - 9000000000)["available"])
        self.assertEqual(bridge.pose_at(None)["reason"], "image_stamp_missing")
        phone = with_robot_pose({"ok": True, "stamp_ns": now - 1000000000}, bridge)
        self.assertEqual(phone["view_heading"], {"body_bearing_deg": 0.0, "map_yaw_deg": 90.0})
        pocket = SimpleNamespace(state=lambda: {"ok": True, "zoom_ratio": 2.0, "age_ms": 30,
                                                "controls": {"pan_deg": {"value": 30.0}, "tilt_deg": {"value": -5.0}}})
        frame = with_robot_pose({"ok": True, "stamp_ns": now - 1000000000}, bridge, pocket)
        self.assertEqual(frame["gimbal"]["pan_deg"], 30.0)
        # Device pan is positive to the right; the body frame is positive to the left.
        self.assertEqual(frame["view_heading"], {"body_bearing_deg": -30.0, "map_yaw_deg": 60.0})
        self.assertNotIn("robot_pose", with_robot_pose({"ok": False, "error": "stale"}, bridge))
        self.assertEqual(with_robot_pose({"ok": True, "stamp_ns": now}, None)["robot_pose"]["reason"],
                         "lidar_backend_disabled")

    def test_point_receipts_say_where_the_point_lies_from_the_pose_at_dispatch(self):
        class Request:
            def get_fields_and_field_types(self):
                return {"owner_id": "string", "goal_id": "string", "x": "double", "y": "double",
                        "map_session_id": "string"}
        class Response:
            accepted = True
            result_json = json.dumps({"ok": True, "status": "accepted"})
        class Future:
            def add_done_callback(self, callback): callback(self)
            def result(self): return Response()
        client = Mock()
        client.wait_for_service.return_value = True
        client.call_async.return_value = Future()
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        bridge.service_call_lock = threading.Lock()
        bridge.node = SimpleNamespace(decision_journal=None)
        bridge.archive = bridge.motion_archive = bridge.deferred = None
        bridge.layers, bridge.layer_errors, bridge.snapshot_cache = {}, {}, None
        # The robot walked 7 m west while the model was thinking; it now faces west at (-7, 0).
        bridge.state_cache = {"map_session_id": "s", "pose": {"x": -7.0, "y": 0.0, "yaw": math.pi}}
        bridge.received = {"state": time.monotonic()}
        bridge.clients = {"set_lidar_goal": (client, SimpleNamespace(Request=Request))}
        result = bridge.request({"op": "set_lidar_goal", "owner_id": "o", "goal_id": "g", "x": 0.0, "y": 3.0})
        self.assertTrue(result["accepted"])
        relative = result["relative_now"]
        self.assertEqual((relative["forward_m"], relative["left_m"], relative["distance_m"], relative["behind"]),
                         (-7.0, -3.0, 7.62, True))
        self.assertEqual(result["dispatch_pose"]["map_session_id"], "s")
        bridge.received["state"] = time.monotonic() - 5
        stale = bridge.request({"op": "set_lidar_goal", "owner_id": "o", "goal_id": "g2", "x": 0.0, "y": 3.0})
        self.assertFalse(stale["relative_now"]["available"])

    def test_points_are_refused_while_lidar_is_down_but_stops_are_held_and_replayed(self):
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        bridge.node = SimpleNamespace(decision_journal=None)
        bridge.archive = None
        bridge.layers, bridge.layer_errors, bridge.snapshot_cache = {}, {}, None
        bridge.state_cache = {"map_session_id": "session-1", "restore_pending": False}
        bridge.received = {"state": time.monotonic()}
        bridge.deferred = DeferredWrites()
        bridge.restart_window_s = 30.0
        client = Mock()
        client.wait_for_service.return_value = False
        bridge.clients = {op: (client, Mock()) for op in (
            "set_lidar_goal", "manage_lidar_queue_v2", "cancel_lidar_goal", "query_lidar_goal")}
        # Direct moves keep working while the group restarts, so a point held
        # now would later target a position computed before the robot moved.
        point = bridge.request({"op": "manage_lidar_queue_v2", "owner_id": "o", "request_id": "r1",
                                "operation": 1, "x": 1.0, "y": 0.0})
        goal = bridge.request({"op": "set_lidar_goal", "owner_id": "o", "goal_id": "r2", "x": 3.0, "y": 0.0})
        for refused in (point, goal):
            self.assertFalse(refused["accepted"])
            self.assertEqual(refused["error"], "lidar_unavailable")
            self.assertFalse(refused["dispatched"])
        stop = bridge.request({"op": "cancel_lidar_goal", "owner_id": "o", "goal_id": "", "reason": "stop"})
        self.assertTrue(stop["ok"] and stop["deferred"], stop)
        client.call_async.assert_not_called()
        # Back and restored: the held stop is replayed so a restored route cannot start.
        client.wait_for_service.return_value = True
        bridge.state_cache = {"map_session_id": "session-2", "restore_pending": False}
        bridge.received["state"] = time.monotonic()
        sent = []
        bridge._dispatch = lambda payload: (sent.append(dict(payload)), {"ok": True, "cancelled": True})[1]
        self.assertEqual(bridge.replay(), 1)
        self.assertEqual([p["op"] for p in sent], ["cancel_lidar_goal"])
        self.assertFalse(bridge.deferred.has_pending())

    def test_integer_values_reach_float_fields_and_build_errors_are_definitive(self):
        class StrictRequest:
            def get_fields_and_field_types(self):
                return {"owner_id": "string", "lx": "double", "duration_s": "double"}
            def __setattr__(self, name, value):
                if name in ("lx", "duration_s") and not isinstance(value, float):
                    raise AssertionError("The '%s' field must be of type 'float'" % name)
                object.__setattr__(self, name, value)
        sent = []
        class Response:
            accepted = True
            result_json = json.dumps({"ok": True, "status": "executing"})
        class Future:
            def add_done_callback(self, callback): callback(self)
            def result(self): return Response()
        client = Mock()
        client.wait_for_service.return_value = True
        client.call_async.side_effect = lambda request: (sent.append(request), Future())[1]
        bridge = object.__new__(LidarRosBridge)
        bridge.service_call_lock = threading.Lock()
        bridge.clients = {"manual_step": (client, SimpleNamespace(Request=StrictRequest))}
        result = bridge.request({"op": "manual_step", "owner_id": "o", "lx": 0, "duration_s": 2})
        self.assertTrue(result["accepted"])
        self.assertEqual((sent[0].lx, sent[0].duration_s), (0.0, 2.0))

        class BrokenRequest(StrictRequest):
            def __setattr__(self, name, value):
                raise ValueError("bad field")
        bridge.clients = {"manual_step": (client, SimpleNamespace(Request=BrokenRequest))}
        broken = bridge.request({"op": "manual_step", "owner_id": "o", "lx": 0.5, "duration_s": 1.0})
        self.assertFalse(broken["accepted"])
        self.assertFalse(broken["dispatched"])
        self.assertEqual(len(sent), 1, "a request that could not be built is never sent")

    def test_long_absent_navigation_is_unavailable_not_deferred(self):
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        bridge.node = SimpleNamespace(decision_journal=None)
        bridge.state_cache = {"map_session_id": "session-1"}
        bridge.received = {"state": time.monotonic() - 120}
        bridge.deferred = DeferredWrites()
        bridge.restart_window_s = 30.0
        client = Mock()
        client.wait_for_service.return_value = False
        bridge.clients = {"set_lidar_goal": (client, Mock())}
        result = bridge.request({"op": "set_lidar_goal", "owner_id": "o", "goal_id": "g", "x": 0.0, "y": 0.0})
        self.assertEqual(result["error"], "lidar_unavailable")
        self.assertFalse(result["accepted"])
        self.assertFalse(bridge.deferred.has_pending())

    def test_snapshot_returns_one_requested_image_without_mutating_cache_or_time(self):
        from test_lidar_grid import bridge_fixture, grid_message, cloud_message
        bridge = bridge_fixture()
        source = copy.deepcopy(bridge.state_cache)
        stamp = time.time_ns()
        bridge.update_esdf(grid_message(stamp=stamp))
        bridge.update_obstacles(cloud_message(stamp=stamp))
        result = bridge.observe(True, "fused")
        self.assertEqual(result["image_base64"], bridge.snapshot_cache["images"]["fused"])
        self.assertNotIn("images", result)
        self.assertEqual(result["stamp_ns"], stamp)
        self.assertEqual(bridge.state_cache, source)
        state = bridge.observe(False)
        self.assertNotIn("image_base64", state)
        bridge.received["state"] -= 10
        self.assertFalse(bridge.observe(False)["ok"])
