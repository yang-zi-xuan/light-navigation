"""Offline tests for Pocket 4 state and images."""
import base64
from concurrent.futures import Future
import copy
import math
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from agent_harness import pocket4_control as control
from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import catalogue
from agent_harness.ros_sensor_bridge import dispatch_request


class FakeState:
    def __init__(self, **values):
        base = dict(connected=True, valid=True, zoom_source="device", last_error="", pan_deg=0.0, tilt_deg=0.0,
                    pan_min_deg=-200.0, pan_max_deg=40.0, tilt_min_deg=-90.0, tilt_max_deg=90.0, zoom_ratio=1.0,
                    zoom_min_ratio=1.0, zoom_max_ratio=4.0, hfov_deg=80.0,
                    pan_writable=True, tilt_writable=True, zoom_writable=True)
        base.update(values)
        self.__dict__.update(base)
        now = time.time_ns()
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=now // 1000000000, nanosec=now % 1000000000))


class ControllerTests(unittest.TestCase):
    service_type = SimpleNamespace(Request=SimpleNamespace)

    def controller(self, message_type=FakeState):
        self.node = Mock(spec=["create_subscription", "destroy_subscription", "create_client", "destroy_client"])
        config = SimpleNamespace(pocket4_state_topic="/sensors/pocket4/state", pocket4_state_freshness_ms=1500,
                                 pocket4_view_service="/sensors/pocket4/set_view")
        with patch.object(control, "Pocket4State", message_type), patch.object(control, "SetPocket4View", self.service_type):
            return control.Pocket4Controller(self.node, config)

    def test_state_reports_angles_ranges_and_errors(self):
        pocket = self.controller()
        self.assertEqual(pocket.state()["error"], "No Pocket 4 state received")
        pocket._state_cb(FakeState(pan_deg=12.345))
        state = pocket.state()
        self.assertTrue(state["ok"])
        self.assertEqual(state["pan_deg"], 12.35)
        self.assertEqual(state["range"]["pan_deg"], [-200.0, 40.0])
        node = SimpleNamespace(
            pocket4=pocket,
            pocket4_frame=lambda: {"ok": True, "stamp_ns": time.time_ns(), "jpeg_base64": "YQ=="},
        )
        frame = dispatch_request("pocket4_image", node, None, None, None)
        self.assertEqual(frame["view_heading"], {"body_bearing_deg": 12.35})
        self.assertEqual(frame["jpeg_base64"], "YQ==")
        pocket._state_cb(FakeState(connected=False, last_error="device disconnected"))
        self.assertEqual(pocket.state()["error"], "device disconnected")

    def test_missing_ros_state_type_leaves_camera_observation_unavailable(self):
        pocket = self.controller(message_type=None)
        self.assertFalse(pocket.state()["ok"])
        self.assertIn("ROS interfaces unavailable", pocket.state()["error"])
        self.node.create_subscription.assert_not_called()

    def test_partial_view_target_reports_acceptance_and_original_readback_separately(self):
        pocket = self.controller()
        pocket._state_cb(FakeState(pan_deg=5.0))
        future = Future()
        future.set_result(SimpleNamespace(success=True, message="accepted", clamped=True,
                                          pan_deg=40.0, tilt_deg=math.nan, zoom_ratio=math.nan))
        client = self.node.create_client.return_value
        client.call_async.return_value = future
        with patch.object(control, "SetPocket4View", self.service_type):
            receipt = pocket.set_view({"pan_deg": 50.0})
        sent = client.call_async.call_args.args[0]
        self.assertEqual(sent.pan_deg, 50.0)
        self.assertTrue(math.isnan(sent.tilt_deg))
        self.assertTrue(receipt["accepted"])
        self.assertTrue(receipt["clamped"])
        self.assertEqual(receipt["targets_sent"], {"pan_deg": 40.0, "tilt_deg": None, "zoom_ratio": None})
        self.assertEqual(receipt["camera_state"]["pan_deg"], 5.0)

    def test_disconnected_and_unsupported_axes_do_not_issue_commands(self):
        pocket = self.controller()
        self.assertEqual(pocket.set_view({"tilt_deg": 15})["error"], "pocket4_unavailable")
        pocket._state_cb(FakeState(tilt_writable=False))
        self.assertEqual(pocket.set_view({"tilt_deg": 15})["error"], "pocket4_axis_unavailable")
        self.assertEqual(pocket.set_view({"pan_deg": math.inf})["error"], "invalid_pocket4_targets")
        self.node.create_client.return_value.call_async.assert_not_called()

    def test_relative_pan_uses_current_heading_for_right_left_and_travel_limit(self):
        pocket = self.controller()
        client = self.node.create_client.return_value
        cases = [(-80.0, -10.0, -90.0, False), (15.0, 10.0, 25.0, False), (35.0, 10.0, 40.0, True)]
        for initial, delta, target, clamped in cases:
            with self.subTest(initial=initial, delta=delta):
                pocket._state_cb(FakeState(pan_deg=initial))
                future = Future()
                future.set_result(SimpleNamespace(success=True, message="accepted", clamped=False,
                                                  pan_deg=target, tilt_deg=5.0, zoom_ratio=math.nan))
                client.call_async.return_value = future
                with patch.object(control, "SetPocket4View", self.service_type):
                    receipt = pocket.set_view({"pan_delta_deg": delta, "tilt_deg": 5.0})
                sent = client.call_async.call_args.args[0]
                self.assertEqual(sent.pan_deg, target)
                self.assertEqual(sent.tilt_deg, 5.0)
                self.assertTrue(receipt["accepted"])
                self.assertEqual(receipt["clamped"], clamped)
                self.assertEqual(receipt["initial_pan_deg"], initial)
                self.assertEqual(receipt["requested_pan_delta_deg"], delta)

    def test_relative_pan_rejects_conflicting_targets_stale_state_and_opposite_clamp(self):
        pocket = self.controller()
        self.assertEqual(pocket.set_view({"pan_deg": 0, "pan_delta_deg": -10})["error"],
                         "invalid_pocket4_targets")
        pocket._state_cb(FakeState())
        with patch.object(control.time, "monotonic_ns", return_value=time.monotonic_ns() + 2_000_000_000):
            self.assertEqual(pocket.set_view({"pan_delta_deg": -10})["error"], "pocket4_unavailable")
        pocket._state_cb(FakeState(pan_deg=math.nan))
        self.assertEqual(pocket.set_view({"pan_delta_deg": -10})["error"], "pocket4_pan_state_unavailable")
        pocket._state_cb(FakeState(pan_deg=-210.0))
        self.assertEqual(pocket.set_view({"pan_delta_deg": -10})["error"], "pocket4_pan_limit")
        self.node.create_client.return_value.call_async.assert_not_called()

    def test_relative_tilt_uses_current_angle_for_up_down_and_travel_limit(self):
        pocket = self.controller()
        client = self.node.create_client.return_value
        cases = [(-25.0, -10.0, -35.0, False), (-35.0, 10.0, -25.0, False), (85.0, 10.0, 90.0, True)]
        for initial, delta, target, clamped in cases:
            with self.subTest(initial=initial, delta=delta):
                pocket._state_cb(FakeState(tilt_deg=initial))
                future = Future()
                future.set_result(SimpleNamespace(success=True, message="accepted", clamped=False,
                                                  pan_deg=math.nan, tilt_deg=target, zoom_ratio=math.nan))
                client.call_async.return_value = future
                with patch.object(control, "SetPocket4View", self.service_type):
                    receipt = pocket.set_view({"tilt_delta_deg": delta})
                sent = client.call_async.call_args.args[0]
                self.assertEqual(sent.tilt_deg, target)
                self.assertTrue(math.isnan(sent.pan_deg))
                self.assertTrue(receipt["accepted"])
                self.assertEqual(receipt["clamped"], clamped)
                self.assertEqual(receipt["initial_tilt_deg"], initial)
                self.assertEqual(receipt["requested_tilt_delta_deg"], delta)

    def test_relative_tilt_can_be_combined_with_absolute_or_relative_pan(self):
        pocket = self.controller()
        pocket._state_cb(FakeState(pan_deg=-35.0, tilt_deg=-10.0))
        client = self.node.create_client.return_value
        future = Future()
        future.set_result(SimpleNamespace(success=True, message="accepted", clamped=False,
                                          pan_deg=-40.0, tilt_deg=-5.0, zoom_ratio=math.nan))
        client.call_async.return_value = future
        for pan in ({"pan_deg": -40.0}, {"pan_delta_deg": -5.0}):
            with self.subTest(pan=pan), patch.object(control, "SetPocket4View", self.service_type):
                receipt = pocket.set_view({**pan, "tilt_delta_deg": 5.0})
                sent = client.call_async.call_args.args[0]
                self.assertEqual((sent.pan_deg, sent.tilt_deg), (-40.0, -5.0))
                self.assertTrue(receipt["accepted"])

    def test_relative_tilt_rejects_conflicts_and_unavailable_travel(self):
        pocket = self.controller()
        self.assertEqual(pocket.set_view({"tilt_deg": 0, "tilt_delta_deg": -10})["error"],
                         "invalid_pocket4_targets")
        pocket._state_cb(FakeState(tilt_writable=False))
        self.assertEqual(pocket.set_view({"tilt_delta_deg": 10})["error"], "pocket4_axis_unavailable")
        pocket._state_cb(FakeState(tilt_deg=math.nan))
        self.assertEqual(pocket.set_view({"tilt_delta_deg": 10})["error"], "pocket4_tilt_state_unavailable")
        pocket._state_cb(FakeState(tilt_deg=95.0))
        self.assertEqual(pocket.set_view({"pan_delta_deg": -10, "tilt_delta_deg": 10})["error"],
                         "pocket4_tilt_limit")
        self.node.create_client.return_value.call_async.assert_not_called()


class Backend:
    def __init__(self):
        self.calls = []
        self.frames = 0

    def request(self, payload, timeout_ms=0):
        self.calls.append(copy.deepcopy(payload))
        operation = payload["op"]
        if operation == "pocket4_state":
            return {"ok": True, "sensor": "pocket4_state", "pan_deg": 30.0}
        if operation in ("pocket4_image", "pocket4_image_hd"):
            self.frames += 1
            stamp = time.time_ns()
            return {"ok": True, "fresh": True, "stamp_ns": stamp, "jpeg_width": 640, "jpeg_height": 360,
                    "jpeg_base64": base64.b64encode(b"frame%d" % self.frames).decode(), "mime_type": "image/jpeg",
                    "gimbal": {"ok": True, "pan_deg": 30.0}}
        if operation == "archive_information":
            return {"ok": True, "information_archive": {"status": "queued"}}
        return {"ok": False, "error": "unexpected"}


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.environment = patch.dict('os.environ', {'LONGAN_POCKET_CAMERA': 'pocket4'})
        self.environment.start()
        self.addCleanup(self.environment.stop)
        self.sources, self.tools = catalogue('pocket4')
        self.tool_patch = patch('agent_harness.codex_tools.TOOLS', self.tools)
        self.tool_patch.start()
        self.addCleanup(self.tool_patch.stop)
    async def test_observe_sources_return_image_and_gimbal(self):
        backend = Backend()
        runtime = RobotRuntime(request=backend.request)
        observation, images = await runtime.observation("pocket4_hd")
        self.assertEqual(observation["source"], "pocket4_hd")
        self.assertEqual(observation["gimbal"]["pan_deg"], 30.0)
        self.assertEqual(images[0]["source"], "pocket4_hd")
        self.assertTrue({"pocket4", "pocket4_hd"} <= set(self.sources))


if __name__ == "__main__":
    unittest.main()
