"""No hardware publisher exists in the fusion sensor bridge."""
import ast
import copy
from pathlib import Path
import json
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
        def service_names(source, function):
            tree = ast.parse(source)
            return {node.args[1].value for node in ast.walk(tree)
                    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and node.func.attr == function and len(node.args) > 1
                    and isinstance(node.args[1], ast.Constant) and isinstance(node.args[1].value, str)}
        clients = service_names(Path(__import__("agent_harness.lidar_ros", fromlist=["x"]).__file__).read_text(encoding="utf8"), "create_client")
        self.assertEqual(clients, {"/g1/navigation/submit", "/g1/navigation/query", "/g1/navigation/cancel",
                                   "/g1/navigation/manage_queue", "/g1/navigation/manage_queue_v2",
                                   "/g1/navigation/manual_step"})
        if adapter.exists():
            # The native C++ queue adapter is the only process serving these names.
            served = set(re.findall(r'create_service<[^>]*>\("(/g1/navigation/[^"]+)"', adapter.read_text(encoding="utf8")))
            self.assertLessEqual(clients, served)

    def test_writes_during_restart_are_deferred_tagged_and_replayed_in_order(self):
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
        first = bridge.request({"op": "manage_lidar_queue_v2", "owner_id": "o", "request_id": "r1",
                                "operation": 1, "x": 1.0, "y": 0.0})
        second = bridge.request({"op": "set_lidar_goal", "owner_id": "o", "goal_id": "r2", "x": 3.0, "y": 0.0,
                                 "map_session_id": "session-0"})
        self.assertEqual((first["status"], second["status"]), ("deferred", "deferred"))
        self.assertTrue(first["accepted"] and first["deferred"])
        self.assertEqual(first["map_session_id"], "session-1", "untagged writes take the session the model last saw")
        self.assertEqual(bridge.deferred.pending()[1]["payload"]["map_session_id"], "session-0",
                         "an explicit session identity is kept")
        client.call_async.assert_not_called()
        held = bridge.request({"op": "query_lidar_goal", "goal_id": "r1"})
        self.assertEqual((held["status"], held["found"]), ("deferred", True))
        # The group is back but still waits for its first pose: keep holding.
        client.wait_for_service.return_value = True
        bridge.state_cache = {"map_session_id": "session-2", "restore_pending": True}
        bridge.received["state"] = time.monotonic()
        self.assertEqual(bridge.replay(), 0)
        third = bridge.request({"op": "manage_lidar_queue_v2", "owner_id": "o", "request_id": "r3",
                                "operation": 5, "x": 5.0, "y": 0.0})
        self.assertEqual(third["status"], "deferred")
        # Restored: replay in arrival order through the normal dispatch path.
        bridge.state_cache = {"map_session_id": "session-2", "restore_pending": False}
        bridge.received["state"] = time.monotonic()
        sent = []
        def dispatch(payload):
            sent.append(dict(payload))
            return {"ok": True, "accepted": True, "status": "queued", "coordinates_transformed_from": "session-1"}
        bridge._dispatch = dispatch
        self.assertEqual(bridge.replay(), 3)
        self.assertEqual([p.get("request_id") or p.get("goal_id") for p in sent], ["r1", "r2", "r3"])
        self.assertEqual([p["map_session_id"] for p in sent], ["session-1", "session-0", "session-2"])
        self.assertFalse(bridge.deferred.has_pending())
        live = bridge.request({"op": "query_lidar_goal", "goal_id": "r1"})
        self.assertEqual(live["status"], "queued")
        self.assertTrue(live["replayed_after_restart"])
        self.assertEqual(live["original_map_session_id"], "session-1")
        self.assertEqual(bridge.observe()["deferred_writes"]["replayed"], 3)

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
        bridge.clients = {"lidar_manual_step": (client, SimpleNamespace(Request=StrictRequest))}
        result = bridge.request({"op": "lidar_manual_step", "owner_id": "o", "lx": 0, "duration_s": 2})
        self.assertTrue(result["accepted"])
        self.assertEqual((sent[0].lx, sent[0].duration_s), (0.0, 2.0))

        class BrokenRequest(StrictRequest):
            def __setattr__(self, name, value):
                raise ValueError("bad field")
        bridge.clients = {"lidar_manual_step": (client, SimpleNamespace(Request=BrokenRequest))}
        broken = bridge.request({"op": "lidar_manual_step", "owner_id": "o", "lx": 0.5, "duration_s": 1.0})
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
        self.assertEqual(result["error"], "navigation_service_unavailable")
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
