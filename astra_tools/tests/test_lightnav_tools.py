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


TOOL_NAMES = {"navigation_observe", "navigation_status", "navigation_submit", "navigation_query", "navigation_stop"}


class ToolSchemaTests(unittest.TestCase):
    def test_model_catalog_and_manual_use_only_lightnav(self):
        self.assertEqual(set(TOOLS), TOOL_NAMES)
        self.assertNotIn("map_fused", TOOLS["navigation_observe"]["inputSchema"]["properties"]["sources"]["items"]["enum"])
        for name in TOOL_NAMES:
            self.assertIn(name, read_manual())
        for name in ("robot_observe", "robot_navigate", "robot_query", "robot_status", "robot_stop",
                     "robot_move", "robot_goal", "robot_arm_move", "set_lidar_goal"):
            self.assertNotIn(name, read_manual())
            with self.assertRaisesRegex(ValueError, "unknown_tool"):
                validate(name, {})


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_observe_submit_query_and_cli_restore(self):
        def request(payload, _timeout):
            if payload["op"] == "phone_image":
                return {"ok": True, "stamp_ns": 15, "observation_token": "sample", "jpeg_base64": "YQ=="}
            if payload["op"] == "archive_information":
                self.assertEqual(payload["images"][0]["data"], "YQ==")
                return {"ok": True, "information_archive": {"status": "queued"}}
            if payload["op"] == "lightnav_status":
                return {"ok": True, "execution_mode": "open_loop"}
            if payload["op"] == "lightnav_navigate":
                self.assertEqual(payload["observation_tokens"], ["sample"])
                return {"ok": True, "request_id": "nav1", "accepted": True}
            if payload["op"] == "lightnav_query":
                self.assertEqual(payload["request_id"], "nav1")
                return {"ok": True, "state": "completed", "reason": "trajectory_elapsed"}
            raise AssertionError(payload)

        runtime = RobotRuntime(request=request)
        observed, frames = await runtime.call("navigation_observe", {"sources": ["phone"], "include_state": True})
        token = observed["observations"][0]["observation_token"]
        self.assertEqual(observed["robot"]["execution_mode"], "open_loop")
        self.assertEqual(frames[0]["data"], "YQ==")
        receipt, _ = await runtime.call("navigation_submit", {"instruction": "向前走", "observation_token": token})
        self.assertTrue(receipt["accepted"])
        restored = RobotRuntime(request=request, saved=runtime.export())
        self.assertEqual(restored.owner, runtime.owner)
        self.assertEqual((await restored.call("navigation_query", {"request_id": receipt["request_id"]}))[0]["state"], "completed")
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
        receipt, _ = await runtime.call("navigation_submit", {"instruction": "向前走", "observation_token": "sample"})
        self.assertTrue(receipt["command_outcome_unknown"])
        await runtime.close()
        self.assertEqual([payload["op"] for payload in requests], ["lightnav_navigate", "lightnav_stop"])
        self.assertEqual(requests[0]["owner_id"], requests[1]["owner_id"])

    async def test_submit_preserves_all_selected_observations(self):
        request = Mock(return_value={"ok": False, "reason": "multiview_backend_unavailable"})
        runtime = RobotRuntime(request=request)
        selected = ["phone-token", "other-view-token"]
        result, _ = await runtime.call("navigation_submit", {
            "instruction": "向前走", "observation_tokens": selected,
        })
        self.assertEqual(request.call_args.args[0]["observation_tokens"], selected)
        self.assertEqual(result["reason"], "multiview_backend_unavailable")
        self.assertFalse(runtime.dispatched)
        await runtime.close()


class McpTests(unittest.IsolatedAsyncioTestCase):
    async def test_native_mcp_lists_five_tools_and_returns_phone_image(self):
        from mcp import Client
        from agent_harness.codex_mcp import create_server

        def request(payload, _timeout):
            if payload["op"] == "phone_image":
                return {"ok": True, "observation_token": "sample", "jpeg_base64": "YQ=="}
            if payload["op"] == "archive_information":
                return {"ok": True, "information_archive": {"status": "queued"}}
            raise AssertionError(payload)

        runtime = RobotRuntime(request=request)
        server = create_server(runtime)
        self.assertEqual(server.name, "astra-navigation")
        async with Client(server) as client:
            tools = (await client.list_tools()).tools
            self.assertEqual({tool.name for tool in tools}, TOOL_NAMES)
            result = await client.call_tool("navigation_observe", {"sources": ["phone"]})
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
        bridge.multiview_config_error = None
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

    def test_unbound_rgb_frame_keeps_picture_without_navigation_token(self):
        self.bridge.navigation.bind_observation.return_value = False
        frame = self.bridge.bind_frame("phone", {"ok": True, "stamp_ns": 10, "jpeg_base64": "YQ=="})
        self.assertNotIn("observation_token", frame)
        self.assertEqual(frame["jpeg_base64"], "YQ==")
        self.assertEqual(frame["navigation_observation_error"], "navigation_image_unavailable")

    def test_rgb_tool_binds_the_exact_snapshot_for_each_source(self):
        self.bridge.navigation.bind_observation.return_value = True
        readers = {
            "phone_image": ("phone", "phone_frame"),
            "phone_image_hd": ("phone_hd", "phone_hd_frame"),
            "realsense_color": ("color", "color_frame"),
            "pocket3_image": ("pocket3", "pocket3_frame"),
            "pocket3_image_hd": ("pocket3_hd", "pocket3_hd_frame"),
            "pocket4_image": ("pocket4", "pocket4_frame"),
            "pocket4_image_hd": ("pocket4_hd", "pocket4_hd_frame"),
        }
        for operation, (source, reader) in readers.items():
            with self.subTest(source=source):
                image = {"ok": True, "stamp_ns": 10, "receive_time_ns": 20, "jpeg_base64": "YQ=="}
                node = SimpleNamespace(**{reader: Mock(return_value=image)})
                camera = SimpleNamespace(state=Mock(return_value={"ok": True}))
                observed = dispatch_request(operation, node, self.bridge, camera, None)
                self.assertEqual(observed["capture_stamp_ns"], 10)
                self.bridge.navigation.bind_observation.assert_called_with(
                    observed["observation_token"], source, 20, b"a", 10)
        camera = SimpleNamespace(state=Mock(return_value={"ok": True}))
        self.bridge.navigation.bind_observation.reset_mock()
        observed = dispatch_request("pocket3_state", SimpleNamespace(), self.bridge, camera, None)
        self.assertNotIn("observation_token", observed)
        self.bridge.navigation.bind_observation.assert_not_called()

    def test_stale_or_invalid_image_does_not_issue_a_token(self):
        for values in (
            {"fresh": False},
            {"ok": False},
            {"jpeg_base64": "invalid base64"},
        ):
            with self.subTest(values=values):
                frame = {"ok": True, "stamp_ns": 10, "jpeg_base64": "YQ==", **values}
                self.assertNotIn("observation_token", self.bridge.bind_frame("phone", frame))
        self.bridge.navigation.bind_observation.assert_not_called()

    def test_realsense_refresh_only_reads_active_color(self):
        self.bridge.node = SimpleNamespace(
            color_frame=Mock(return_value={"ok": True, "receive_time_ns": 20, "jpeg_base64": "YQ==",
                                          "source": "zmq", "capture_time_ns": 10, "clock": "unix_time"}))
        self.bridge.navigation.active_sources.return_value = ("phone",)
        self.bridge.poll_color_frame()
        self.bridge.node.color_frame.assert_not_called()
        self.bridge.navigation.active_sources.return_value = ("phone", "color")
        self.bridge.poll_color_frame()
        self.bridge.navigation.add_frame.assert_called_once_with("color", 20, b"a", 10)

    def test_host_receipt_time_does_not_substitute_for_sensor_capture_time(self):
        frame = self.bridge.bind_frame("color", {
            "ok": True, "source": "zmq", "clock": "host_time", "capture_time_ns": 10,
            "receive_time_ns": 20, "jpeg_base64": "YQ==",
        })
        self.assertIn("observation_token", frame)
        self.assertNotIn("capture_stamp_ns", frame)
        self.bridge.navigation.bind_observation.assert_called_once_with(
            frame["observation_token"], "color", 20, b"a", None)

    def test_publish_transmits_body_relative_model_waypoints(self):
        bridge = self.bridge
        bridge.Pose2D = SimpleNamespace
        bridge.MincoTrajectory = lambda: SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace()))
        bridge.trajectory = Mock()
        bridge.session_id = "session"
        bridge.last_command_stamp = bridge.last_generation = 0
        bridge.publish_lock = threading.Lock()
        bridge.generations = OrderedDict()
        bridge.node = Mock()
        bridge.node.get_clock().now.return_value.nanoseconds = 2_000_000_010
        context = {"task_id": "chat1", "task_started_at_ns": 123, "source": "astra_mcp"}
        curve = LightNavTrajectory(
            request_id="nav1", sequence=1, stamp_ns=10,
            waypoints=tuple(Pose2D(i, -i, i / 10) for i in range(1, 11)),
            waypoint_dt_s=.15, archive_context=context, attempt_id="attempt1",
        )
        bridge.publish(curve)
        bridge.node.decision_journal.emit.assert_called_once_with(
            "lightnav.request.state", archive_model="ros_bridge", request_id="nav1", attempt_id="attempt1",
            generation=1, state="published", topic="/minco_trajectory", command_stamp_ns=2_000_000_010,
            frame_stamp_ns=10, waypoint_source="lightnav", waypoint_frame="g1_base_link", waypoint_dt_s=.15,
            waypoints=[[i, -i, i / 10] for i in range(1, 11)], **context)
        path = bridge.trajectory.publish.call_args.args[0]
        self.assertEqual(path.header.stamp.sec, 2)
        self.assertEqual(path.header.stamp.nanosec, 10)
        self.assertEqual(path.header.frame_id, "g1_base_link")
        self.assertEqual(path.waypoint_dt_s, .15)
        self.assertEqual([(point.x, point.y, point.theta) for point in path.waypoints],
                         [(i, -i, i / 10) for i in range(1, 11)])
        payload = {"session_id": "session", "generation": 1, "reason": "trajectory_elapsed", "has_path": False}
        bridge.on_tracker_status(SimpleNamespace(data=json.dumps(payload)))
        bridge.navigation.update_tracker_status.assert_called_once_with(
            {**payload, "request_id": "nav1", "trajectory_sequence": 1})
        bridge.node.gps_fix.assert_not_called()

        position = {"coordinate_system": "WGS84", "latitude": 12.34, "longitude": 56.78, "stamp_ns": 100}
        bridge.node.gps_fix.return_value = {"ok": True, **position}
        active = {**payload, "reason": "waypoint_tracking", "has_path": True, "progress_m": .25}
        bridge.on_tracker_status(SimpleNamespace(data=json.dumps(active)))
        bridge.navigation.update_tracker_status.assert_called_with({
            **active, "request_id": "nav1", "trajectory_sequence": 1,
            "measured_position": {"source": "phone_gps", **position},
        })


if __name__ == "__main__":
    unittest.main()
