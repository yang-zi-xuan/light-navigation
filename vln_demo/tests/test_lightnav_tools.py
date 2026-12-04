from collections import OrderedDict
import json
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import TOOLS, validate
from agent_harness.lightnav import LightNavTrajectory, Pose2D
from agent_harness.lightnav_ros import LightNavRosBridge
from agent_harness.navigation_manual import read_manual
from agent_harness.ros_sensor_bridge import dispatch_request


TOOL_NAMES = {"robot_observe", "robot_status", "robot_navigate", "robot_query", "robot_stop"}


class ToolSchemaTests(unittest.TestCase):
    def test_model_catalog_and_manual_use_only_lightnav(self):
        self.assertEqual(set(TOOLS), TOOL_NAMES)
        self.assertNotIn("map_fused", TOOLS["robot_observe"]["inputSchema"]["properties"]["sources"]["items"]["enum"])
        for name in TOOL_NAMES:
            self.assertIn(name, read_manual())
        for name in ("robot_move", "robot_goal", "robot_arm_move", "set_lidar_goal"):
            self.assertNotIn(name, read_manual())
            with self.assertRaisesRegex(ValueError, "unknown_tool"):
                validate(name, {})


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_observe_submit_query_and_cli_restore(self):
        def request(payload, _timeout):
            if payload == "phone_image":
                return {"ok": True, "stamp_ns": 15, "observation_token": "sample", "jpeg_base64": "YQ=="}
            if payload["op"] == "archive_information":
                self.assertEqual(payload["images"][0]["data"], "YQ==")
                return {"ok": True, "information_archive": {"status": "queued"}}
            if payload["op"] == "lightnav_status":
                return {"ok": True, "odometry": {"x": 1}}
            if payload["op"] == "lightnav_navigate":
                self.assertEqual(payload["observation_token"], "sample")
                return {"ok": True, "request_id": "nav1", "accepted": True}
            if payload["op"] == "lightnav_query":
                self.assertEqual(payload["request_id"], "nav1")
                return {"ok": True, "state": "reached"}
            raise AssertionError(payload)

        runtime = RobotRuntime(request=request)
        observed, frames = await runtime.call("robot_observe", {"sources": ["phone"], "include_state": True})
        token = observed["observations"][0]["observation_token"]
        self.assertEqual(observed["robot"]["odometry"]["x"], 1)
        self.assertEqual(frames[0]["data"], "YQ==")
        receipt, _ = await runtime.call("robot_navigate", {"instruction": "向前走", "observation_token": token})
        self.assertTrue(receipt["accepted"])
        restored = RobotRuntime(request=request, saved=runtime.export())
        self.assertEqual(restored.owner, runtime.owner)
        self.assertEqual((await restored.call("robot_query", {"request_id": receipt["request_id"]}))[0]["state"], "reached")
        await restored.close(cancel=False)
        await runtime.close(cancel=False)

    async def test_unknown_dispatch_is_cancelled_on_disconnect(self):
        requests = []

        def request(payload, _timeout):
            requests.append(payload)
            if payload["op"] == "lightnav_navigate":
                return {"ok": False, "transport_unknown": True}
            if payload["op"] == "lightnav_stop":
                return {"ok": True, "stopped": True}
            raise AssertionError(payload)

        runtime = RobotRuntime(request=request)
        receipt, _ = await runtime.call("robot_navigate", {"instruction": "向前走", "observation_token": "sample"})
        self.assertTrue(receipt["command_outcome_unknown"])
        await runtime.close()
        self.assertEqual([payload["op"] for payload in requests], ["lightnav_navigate", "lightnav_stop"])
        self.assertEqual(requests[0]["owner_id"], requests[1]["owner_id"])


class McpTests(unittest.IsolatedAsyncioTestCase):
    async def test_native_mcp_lists_five_tools_and_returns_phone_image(self):
        from mcp import Client
        from agent_harness.codex_mcp import create_server

        def request(payload, _timeout):
            if payload == "phone_image":
                return {"ok": True, "observation_token": "sample", "jpeg_base64": "YQ=="}
            if payload["op"] == "archive_information":
                return {"ok": True, "information_archive": {"status": "queued"}}
            raise AssertionError(payload)

        runtime = RobotRuntime(request=request)
        async with Client(create_server(runtime)) as client:
            tools = (await client.list_tools()).tools
            self.assertEqual({tool.name for tool in tools}, TOOL_NAMES)
            result = await client.call_tool("robot_observe", {"sources": ["phone"]})
            self.assertFalse(result.is_error)
            self.assertEqual(json.loads(result.content[0].text)["observations"][0]["observation_token"], "sample")
            self.assertEqual(result.content[1].data, "YQ==")
        await runtime.close()


class BridgeTests(unittest.TestCase):
    def setUp(self):
        bridge = LightNavRosBridge.__new__(LightNavRosBridge)
        bridge.navigation = Mock()
        bridge.request_owners = OrderedDict()
        bridge.motion_owner = None
        self.bridge = bridge

    def test_owner_queries_and_stops_only_own_request(self):
        self.bridge.navigation.navigate.side_effect = [
            {"ok": True, "request_id": "first"}, {"ok": True, "request_id": "second"},
        ]
        self.bridge.navigation.stop.return_value = {"ok": True, "stopped": True}
        for owner in ("owner1", "owner2"):
            result = self.bridge.request({"op": "lightnav_navigate", "owner_id": owner,
                                          "instruction": "forward", "observation_token": "image"})
            self.assertTrue(result["accepted"])
        result = self.bridge.request({"op": "lightnav_query", "owner_id": "owner1", "request_id": "second"})
        self.assertEqual(result["error"], "request_id_unknown")
        result = self.bridge.request({"op": "lightnav_stop", "owner_id": "owner1", "reason": "closed"})
        self.assertFalse(result["cancelled"])
        self.bridge.navigation.stop.assert_not_called()
        result = self.bridge.request({"op": "lightnav_stop", "owner_id": "owner2", "reason": "requested"})
        self.assertTrue(result["stopped"])
        self.bridge.navigation.stop.assert_called_once_with("requested")

    def test_unknown_owner_does_not_claim_stop_after_bridge_restart(self):
        result = self.bridge.request({"op": "lightnav_stop", "owner_id": "previous", "reason": "requested"})
        self.assertFalse(result["ok"])
        self.assertTrue(result["command_outcome_unknown"])
        self.bridge.navigation.stop.assert_not_called()

    def test_old_bridge_motion_requests_do_not_dispatch(self):
        for name in ("set_lidar_goal", "manage_lidar_queue", "direct_step", "arm_submit"):
            reply = dispatch_request('{"op":"%s"}' % name, SimpleNamespace(), self.bridge, None, None)
            self.assertEqual(reply, {"ok": False, "error": "unknown request"})
        self.bridge.navigation.navigate.assert_not_called()

    def test_missing_window_keeps_picture_but_offers_no_navigation_token(self):
        self.bridge.navigation.bind_observation.return_value = False
        frame = self.bridge.bind_frame({"ok": True, "stamp_ns": 10, "jpeg_base64": "YQ=="})
        self.assertNotIn("observation_token", frame)
        self.assertEqual(frame["jpeg_base64"], "YQ==")
        self.assertEqual(frame["navigation_observation_error"], "continuous_camera_observation_unavailable")

    def test_pair_uses_same_command_stamp_and_all_model_poses(self):
        def create_goal():
            return SimpleNamespace(
                header=SimpleNamespace(stamp=SimpleNamespace()),
                pose=SimpleNamespace(position=SimpleNamespace(), orientation=SimpleNamespace()),
            )

        bridge = self.bridge
        bridge.PoseStamped = create_goal
        bridge.Point = SimpleNamespace
        bridge.MincoTrajectory = SimpleNamespace
        bridge.goal = Mock()
        bridge.trajectory = Mock()
        bridge.session_id = "session"
        bridge.last_command_stamp = bridge.last_generation = 0
        bridge.publish_lock = threading.Lock()
        bridge.generations = OrderedDict()
        bridge.node = Mock()
        bridge.node.get_clock().now.return_value.nanoseconds = 2_000_000_010
        curve = LightNavTrajectory(
            request_id="nav1", sequence=1, stamp_ns=10, frame_id="map",
            origin=Pose2D(0, 0, 0), waypoints=tuple(Pose2D(i, -i, i / 10) for i in range(1, 11)),
            waypoint_dt_s=.15,
        )
        bridge.publish(curve)
        goal = bridge.goal.publish.call_args.args[0]
        path = bridge.trajectory.publish.call_args.args[0]
        self.assertEqual(goal.header.stamp.sec, 2)
        self.assertEqual(goal.header.stamp.nanosec, 10)
        self.assertEqual(goal.header, path.header)
        self.assertEqual(path.piece_n, 10)
        self.assertEqual(path.times, [.15] * 10)
        self.assertEqual([(point.x, point.y) for point in path.points], [(i, -i) for i in range(1, 10)])
        self.assertEqual(path.waypoint_yaws, [i / 10 for i in range(11)])
        self.assertEqual(path.tail_position[:2], [goal.pose.position.x, goal.pose.position.y])
        payload = {"session_id": "session", "generation": 1, "reason": "goal_reached", "has_path": True}
        bridge.on_tracker_status(SimpleNamespace(data=json.dumps(payload)))
        bridge.navigation.update_tracker_status.assert_called_once_with(
            {**payload, "request_id": "nav1", "trajectory_sequence": 1})


if __name__ == "__main__":
    unittest.main()
