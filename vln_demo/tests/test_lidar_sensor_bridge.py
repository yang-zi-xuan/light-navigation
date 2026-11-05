"""No hardware publisher exists in the fusion sensor bridge."""
import ast
import copy
from pathlib import Path
import json
import os
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from agent_harness import ros_subscribers as sensors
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
        manager = root / "lidar_navigation/src/g1_navigation/lidar_fusion/lidar_fusion/node.py"
        def service_names(source, function):
            tree = ast.parse(source)
            return {node.args[1].value for node in ast.walk(tree)
                    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and node.func.attr == function and len(node.args) > 1
                    and isinstance(node.args[1], ast.Constant) and isinstance(node.args[1].value, str)}
        clients = service_names(Path(__import__("agent_harness.lidar_ros", fromlist=["x"]).__file__).read_text(encoding="utf8"), "create_client")
        self.assertEqual(clients, {"/g1/navigation/submit", "/g1/navigation/query", "/g1/navigation/cancel",
                                   "/g1/navigation/manage_queue", "/g1/navigation/manage_queue_v2"})
        if manager.exists():
            self.assertLessEqual(clients, service_names(manager.read_text(encoding="utf8"), "create_service"))

    def test_snapshot_returns_one_requested_image_without_mutating_cache_or_time(self):
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        source = {"map_session_id": "map1", "control_epoch": 7, "snapshot_id": "s1", "observation_stamp_ns": 1234,
                  "pose_stamp_ns": 2345, "images": {"overview": "original_png_bytes", "local": "different_png_bytes"}}
        bridge.snapshot_cache = copy.deepcopy(source)
        bridge.state_cache = {key: val for key, val in source.items() if key != "images"}
        bridge.received = {"snapshot": time.monotonic(), "state": time.monotonic()}
        result = bridge.observe(True, "local")
        self.assertEqual(result["image_base64"], "different_png_bytes")
        self.assertNotIn("images", result)
        self.assertEqual(result["stamp_ns"], 1234)
        self.assertEqual(bridge.snapshot_cache, source)
        state = bridge.observe(False)
        self.assertNotIn("image_base64", state)
        bridge.received["state"] -= 10
        self.assertFalse(bridge.observe(False)["ok"])
