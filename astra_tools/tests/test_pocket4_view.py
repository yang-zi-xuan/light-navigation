"""Offline tests for Pocket 4 state and images."""
import base64
import copy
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
                    zoom_min_ratio=1.0, zoom_max_ratio=4.0, hfov_deg=80.0)
        base.update(values)
        self.__dict__.update(base)
        now = time.time_ns()
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=now // 1000000000, nanosec=now % 1000000000))


class ControllerTests(unittest.TestCase):
    def controller(self, message_type=FakeState):
        self.node = Mock(spec=["create_subscription", "destroy_subscription"])
        config = SimpleNamespace(pocket4_state_topic="/sensors/pocket4/state", pocket4_state_freshness_ms=1500)
        with patch.object(control, "Pocket4State", message_type):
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
