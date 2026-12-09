import base64
from collections import OrderedDict
import json
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import TOOLS, validate
from agent_harness.lightnav import LightNavTrajectory, Pose2D
from agent_harness.lightnav_ros import LightNavRosBridge
from agent_harness.navigation_manual import read_manual
from agent_harness.ros_sensor_bridge import dispatch_request, encode_response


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
                return {"ok": True, "stamp_ns": 15, "jpeg_base64": "YQ=="}
            if payload["op"] == "archive_information":
                self.assertEqual(payload["images"][0]["data"], "YQ==")
                return {"ok": True, "information_archive": {"status": "queued"}}
            if payload["op"] == "lightnav_status":
                return {"ok": True, "execution_mode": "lidar_closed_loop"}
            if payload["op"] == "lightnav_navigate":
                self.assertEqual(payload["instruction"], "向前走")
                return {"ok": True, "request_id": "nav1", "accepted": True}
            if payload["op"] == "lightnav_query":
                self.assertEqual(payload["request_id"], "nav1")
                return {"ok": True, "state": "completed", "reason": "model_stop"}
            raise AssertionError(payload)

        runtime = RobotRuntime(request=request)
        observed, frames = await runtime.call("navigation_observe", {"sources": ["phone"], "include_state": True})
        self.assertEqual(observed["robot"]["execution_mode"], "lidar_closed_loop")
        self.assertEqual(frames[0]["data"], "YQ==")
        receipt, _ = await runtime.call("navigation_submit", {"instruction": "向前走"})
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
        receipt, _ = await runtime.call("navigation_submit", {"instruction": "向前走"})
        self.assertTrue(receipt["command_outcome_unknown"])
        await runtime.close()
        self.assertEqual([payload["op"] for payload in requests], ["lightnav_navigate", "lightnav_stop"])
        self.assertEqual(requests[0]["owner_id"], requests[1]["owner_id"])

    async def test_voice_and_mcp_use_the_same_submission_contract(self):
        request = Mock(return_value={"ok":True,"accepted":True,"request_id":"nav"})
        runtime = RobotRuntime(request=request)
        result = await runtime.netnav_submit("full route", call_id="tool1")
        self.assertTrue(result["accepted"])
        sent = request.call_args.args[0]
        self.assertEqual((sent["op"],sent["instruction"],sent["call_id"]),("lightnav_navigate","full route","tool1"))
        self.assertEqual(sent["camera_source"], "insta360")
        self.assertNotIn("amap_target_request_id", sent)
        await runtime.netnav_submit("full route", preview=True, amap_target_request_id="target_123")
        self.assertEqual(request.call_args.args[0]["op"],"netnav_preview")
        self.assertEqual(request.call_args.args[0]["camera_source"], "insta360")
        self.assertEqual(request.call_args.args[0]["amap_target_request_id"], "target_123")
        await runtime.close(cancel=False)

    async def test_submission_preserves_both_caller_and_selected_camera(self):
        request = Mock(return_value={"ok": True, "accepted": True, "request_id": "test"})
        runtime = RobotRuntime(request=request, source="lightnav_console")
        for args, expected in [({"instruction": "go"}, "phone"),
                               ({"instruction": "go", "source": "insta360"}, "insta360")]:
            reply, _ = await runtime.call("navigation_submit", args)
            self.assertTrue(reply["accepted"])
            payload = request.call_args.args[0]
            self.assertEqual((payload["source"], payload["camera_source"]), ("lightnav_console", expected))
        await runtime.close(cancel=False)


class McpTests(unittest.IsolatedAsyncioTestCase):
    async def test_native_mcp_lists_five_tools_and_returns_phone_image(self):
        from mcp import Client
        from agent_harness.codex_mcp import create_server

        def request(payload, _timeout):
            if payload["op"] == "phone_image":
                return {"ok": True, "jpeg_base64": "YQ=="}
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
            self.assertEqual(json.loads(result.content[0].text)["observations"][0]["source"], "phone")
            self.assertEqual(result.content[1].data, "YQ==")
        await runtime.close()


class BridgeTests(unittest.TestCase):
    def setUp(self):
        bridge = LightNavRosBridge.__new__(LightNavRosBridge)
        bridge.navigation = Mock()
        bridge.navigation.odometry_source = "body"
        bridge.request_owners = OrderedDict()
        bridge.closed_owners = OrderedDict()
        bridge.motion_owner = None
        bridge.preview = False
        bridge.shadow = None
        bridge.journal = None
        bridge.cancel = Mock()
        bridge.cancel.service_is_ready.return_value = True
        self.bridge = bridge

    def test_owner_queries_and_stops_only_own_request(self):
        self.bridge.navigation.navigate.side_effect = [
            {"ok": True, "accepted":True, "request_id": "first"}, {"ok": True, "accepted":True, "request_id": "second"},
        ]
        self.bridge.navigation.stop.return_value = {"ok": True, "stopped": True}
        for owner in ("owner1", "owner2"):
            result = self.bridge.request({"op": "lightnav_navigate", "owner_id": owner,
                                          "instruction": "forward"})
            self.assertTrue(result["accepted"])
        result = self.bridge.request({"op": "lightnav_query", "owner_id": "owner1", "request_id": "second"})
        self.assertEqual(result["error"], "request_id_unknown")
        self.bridge.navigation.query.assert_not_called()
        self.bridge.request({"op": "lightnav_query", "owner_id": "owner1", "request_id": "first", "quiet": True})
        self.bridge.navigation.query.assert_called_once_with("first", quiet=True)
        result = self.bridge.request({"op": "lightnav_stop", "owner_id": "owner1", "reason": "closed"})
        self.assertFalse(result["cancelled"])
        self.bridge.navigation.stop.assert_not_called()
        result = self.bridge.request({"op": "lightnav_stop", "owner_id": "owner2", "reason": "requested"})
        self.assertTrue(result["stopped"])
        self.bridge.navigation.stop.assert_called_once_with("requested")

    def test_destination_id_is_bound_to_the_submitted_task(self):
        self.bridge.navigation.navigate.return_value = {"ok": True, "accepted": True, "request_id": "nav"}
        payload = {"op": "lightnav_navigate", "owner_id": "owner", "instruction": "走到门口"}
        for invalid in (False, "", " "):
            self.assertEqual(self.bridge.request(dict(payload, amap_target_request_id=invalid))["reason"],
                             "invalid_arguments")
        self.assertTrue(self.bridge.request(dict(payload, amap_target_request_id="target_123"))["accepted"])
        self.bridge.navigation.navigate.assert_called_once_with("走到门口", camera_source="phone",
                                                                amap_target_request_id="target_123")

    def test_unknown_owner_does_not_claim_stop_after_bridge_restart(self):
        result = self.bridge.request({"op": "lightnav_stop", "owner_id": "previous", "reason": "requested"})
        self.assertFalse(result["ok"])
        self.assertTrue(result["command_outcome_unknown"])
        self.bridge.navigation.stop.assert_not_called()

    def test_close_fences_an_owner_before_a_late_motion_write(self):
        self.bridge.request({"op": "lightnav_stop", "owner_id": "closed", "reason": "disconnected",
                             "close_session": True})
        reply = self.bridge.request({"op": "lightnav_navigate", "owner_id": "closed", "instruction":"go"})
        self.assertEqual(reply["reason"], "session_closed")
        self.bridge.navigation.turn.assert_not_called()

    def test_media_sample_preserves_capture_time_without_logging_or_binding(self):
        journal = Mock()
        payload = {"op": "phone_image", "media": True, "task_id": "session", "task_started_at_ns": 10}
        node = SimpleNamespace(phone_frame=lambda: {"ok": True, "stamp_ns": 20, "jpeg_base64": "YQ=="},
                               decision_journal=journal)
        reply = json.loads(encode_response(json.dumps(payload), node, self.bridge, None, None))
        self.assertEqual(reply["capture_stamp_ns"], 20)
        self.assertEqual(reply["jpeg_base64"], "YQ==")
        self.bridge.navigation.bind_observation.assert_not_called()
        journal.emit.assert_not_called()

    def test_gimbal_targets_route_only_when_pocket4_is_configured(self):
        camera = Mock()
        camera.set_view.return_value = {"ok": True}
        node = SimpleNamespace(pocket4=camera)
        payload = json.dumps({"op": "pocket4_set_view", "pan_deg": -25, "zoom_ratio": 2})
        with patch("agent_harness.ros_sensor_bridge.active_pocket_camera", return_value="none"):
            self.assertFalse(dispatch_request(payload, node, self.bridge, None, None)["ok"])
        with patch("agent_harness.ros_sensor_bridge.active_pocket_camera", return_value="pocket4"):
            self.assertTrue(dispatch_request(payload, node, self.bridge, None, None)["ok"])
        camera.set_view.assert_called_once_with({"pan_deg": -25, "zoom_ratio": 2})

    def test_relative_angles_reach_the_gimbal_controller(self):
        camera = Mock()
        camera.set_view.return_value = {"ok": True}
        node = SimpleNamespace(pocket4=camera)
        targets = {"pan_delta_deg": -10, "tilt_delta_deg": 10}
        payload = json.dumps({"op": "pocket4_set_view", **targets})
        with patch("agent_harness.ros_sensor_bridge.active_pocket_camera", return_value="pocket4"):
            self.assertTrue(dispatch_request(payload, node, self.bridge, None, None)["ok"])
        camera.set_view.assert_called_once_with(targets)

    def test_shared_gimbal_routes_to_only_the_configured_camera(self):
        pocket3 = Mock()
        pocket4 = Mock()
        for controller in (pocket3, pocket4):
            controller.set_view.return_value = {"ok": True}
        node = SimpleNamespace(pocket4=pocket4)
        targets = {"pan_delta_deg": -10, "tilt_delta_deg": 5}
        payload = json.dumps({"op": "pocket_set_view", **targets, "call_id": "view-1"})
        for camera, controller in (("pocket3", pocket3), ("pocket4", pocket4)):
            with self.subTest(camera=camera):
                with patch("agent_harness.ros_sensor_bridge.active_pocket_camera", return_value=camera):
                    reply = dispatch_request(payload, node, self.bridge, pocket3, None)
                self.assertEqual(reply, {"ok": True, "camera": camera})
                controller.set_view.assert_called_once_with(targets)
        with patch("agent_harness.ros_sensor_bridge.active_pocket_camera", return_value="none"):
            reply = dispatch_request(payload, node, self.bridge, pocket3, None)
        self.assertEqual(reply["error"], "pocket_camera_unavailable")
        pocket3.set_view.assert_called_once()
        pocket4.set_view.assert_called_once()

    def test_shared_gimbal_rejects_unknown_arguments_and_legacy_pocket4_never_moves_pocket3(self):
        pocket3 = Mock()
        with patch("agent_harness.ros_sensor_bridge.active_pocket_camera", return_value="pocket3"):
            for operation, error in (("pocket_set_view", "invalid_pocket_targets"),
                                     ("pocket4_set_view", "pocket4_unavailable")):
                payload = json.dumps({"op": operation, "pan_deg": -10, "roll_deg": 5})
                reply = dispatch_request(payload, SimpleNamespace(), self.bridge, pocket3, None)
                self.assertEqual(reply["error"], error)
        pocket3.set_view.assert_not_called()

    def test_old_bridge_motion_requests_do_not_dispatch(self):
        for name in ("set_lidar_goal", "manage_lidar_queue", "direct_step", "arm_submit"):
            reply = dispatch_request('{"op":"%s"}' % name, SimpleNamespace(), self.bridge, None, None)
            self.assertEqual(reply, {"ok": False, "error": "unknown request"})
        self.bridge.navigation.navigate.assert_not_called()

    def test_pocket3_observation_uses_only_the_gimbal_pose_of_its_jpeg(self):
        node = SimpleNamespace(pocket3_frame=lambda: {"ok": True, "stamp_ns": 20, "jpeg_base64": "YQ=="})
        camera = Mock()
        camera.gimbal_at.return_value = {"pan_deg": -28.0, "tilt_deg": 5.0, "zoom_ratio": 1.0,
                                        "gimbal_sample_before_ns": 10, "gimbal_sample_after_ns": 30}
        request = json.dumps({"op": "pocket3_image", "media": True})
        observed = dispatch_request(request, node, None, camera, None)
        camera.gimbal_at.assert_called_once_with(20)
        self.assertEqual(observed["gimbal"]["capture_stamp_ns"], observed["capture_stamp_ns"])
        self.assertEqual(observed["view_heading"], {"body_bearing_deg": -28.0})
        self.assertEqual(observed["stamp_basis"], "host_video_ingest")
        self.assertEqual(observed["view_pose"], {"capture_stamp_ns": 20, "body_yaw_deg": -28.0,
                                                "body_pitch_deg": 5.0, "calibrated": False,
                                                "stamp_basis": "host_video_ingest"})
        camera.gimbal_at.return_value["mount_yaw_deg"] = 30.0
        aligned = dispatch_request(request, node, None, camera, None)
        self.assertEqual(aligned["view_pose"]["body_yaw_deg"], 2.0)
        self.assertTrue(aligned["view_pose"]["calibrated"])
        camera.gimbal_at.return_value = None
        unmatched = dispatch_request(request, node, None, camera, None)
        self.assertTrue(unmatched["ok"])
        self.assertEqual(unmatched["jpeg_base64"], "YQ==")
        self.assertFalse(unmatched["gimbal"]["ok"])
        self.assertNotIn("view_heading", unmatched)
        self.assertNotIn("view_pose", unmatched)
        camera.state.assert_not_called()

    def test_preview_uses_its_own_bridge_operation_and_never_falls_back_to_motion(self):
        navigation = Mock()
        payload = {"op": "netnav_preview", "instruction": "向前", "frames": []}
        navigation.request.return_value = {"ok": True, "state": "preview_completed"}
        reply = dispatch_request(json.dumps(payload), SimpleNamespace(), navigation, None, None)
        self.assertEqual(reply["state"], "preview_completed")
        navigation.request.assert_called_once_with(payload)
        navigation.request.side_effect = RuntimeError("preview unavailable")
        response = json.loads(encode_response(json.dumps(payload), SimpleNamespace(), navigation, None, None))
        self.assertEqual(response["error"], "bridge_request_failed")
        self.assertNotIn("command_outcome_unknown", response)

    def test_publish_transmits_body_relative_model_waypoints(self):
        bridge = self.bridge
        bridge.Pose2D = SimpleNamespace
        bridge.Trajectory = lambda: SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace()))
        bridge.trajectory = Mock()
        bridge.session_id = "session"
        bridge.last_command_stamp = bridge.last_generation = 0
        bridge.publish_lock = threading.Lock()
        bridge.generations = OrderedDict()
        bridge.node = Mock()
        bridge.node.get_clock().now.return_value.nanoseconds = 2_000_000_010
        curve = LightNavTrajectory("nav1",1,3,10,tuple(Pose2D(i,-i,i/10) for i in range(1,11)),.1,
                                   localization_revision_ns=7)
        bridge.publish(curve)
        msg=bridge.trajectory.publish.call_args.args[0]
        self.assertEqual(msg.inference_sequence,3)
        self.assertEqual(msg.navigation_generation,1)
        self.assertEqual(msg.observation_capture_stamp_ns,10)
        self.assertEqual(msg.localization_revision_ns,7)
        self.assertEqual(msg.header.frame_id,"g1_base_link")
        self.assertEqual(msg.waypoints[-1].y,-10)
        status = {"session_id":"session","generation":1,"reason":"trajectory_replaced","localization_revision_ns":7,
                  "odometry_source":"body"}
        bridge.on_tracker_status(SimpleNamespace(data=json.dumps(dict(status, odometry_source="lidar"))))
        bridge.navigation.update_localization.assert_not_called()
        bridge.navigation.update_tracker_status.assert_not_called()
        bridge.on_tracker_status(SimpleNamespace(data=json.dumps(status)))
        bridge.navigation.update_tracker_status.assert_called_once_with(
            dict(status,request_id="nav1",trajectory_sequence=1))
        restarted = dict(status, localization_revision_ns=8, reason="localization_reset")
        bridge.on_tracker_status(SimpleNamespace(data=json.dumps(restarted)))
        bridge.navigation.update_localization.assert_called_with(restarted)
        self.assertEqual(bridge.navigation.update_tracker_status.call_count, 1)

    def test_service_status_accounts_for_another_owners_preview(self):
        self.bridge.navigation.status.return_value = {"camera_source":"phone", "active_request_id":None}
        self.bridge.frame_join = Mock()
        self.bridge.shadow = Mock(motion_owner="voice-owner")
        self.bridge.shadow.navigation.status.return_value = {"active_request_id":"voice-preview"}
        status = self.bridge.request({"op":"lightnav_status"})
        self.assertIsNone(status["active_request_id"])
        self.assertEqual(status["preview_active_request_id"], "voice-preview")

    def test_model_stop_checks_capture_and_revision_while_explicit_stop_is_unconditional(self):
        from concurrent.futures import Future
        bridge = self.bridge
        bridge.publish_lock = threading.Lock()
        bridge.CancelLightNavTracking = SimpleNamespace(Request=SimpleNamespace)
        bridge.last_generation = 14
        bridge.session_id = "session"
        future = Future()
        future.set_result(SimpleNamespace(stopped=True, reason="stopped"))
        bridge.cancel.call_async.return_value = future
        for guard in [(7, 9000), ()]:
            self.assertTrue(bridge.cancel_tracker(*guard)["stopped"])
            sent = bridge.cancel.call_async.call_args.args[0]
            self.assertEqual((sent.session_id, sent.through_generation), ("session", 14))
            self.assertEqual((sent.expected_localization_revision_ns, sent.observation_capture_stamp_ns),
                             guard or (0, 0))


if __name__ == "__main__":
    unittest.main()
