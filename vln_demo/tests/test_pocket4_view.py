"""Pocket 4 view path: validation, arrival wait, post-move image."""
import asyncio
import base64
import copy
import math
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

from agent_harness import pocket4_control as control
from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import catalogue, validate
from agent_harness.model_projection import compact_codex_result


STATE = {"ok": True, "pan_deg": 10.0, "tilt_deg": -5.0, "zoom_ratio": 2.0}


class ViewRequestTests(unittest.TestCase):
    def test_validation_needs_one_axis_and_rejects_bad_values(self):
        self.assertEqual(control.validate_view_request({"pan_deg": 30})["pan_deg"], 30.0)
        for bad in ({}, {"zoom": 0}, {"pan_deg": "left"}, {"tilt_deg": math.nan}, {"relative": 1, "pan_deg": 1},
                    {"pan_deg": 1, "speed": 2}, {"pan_deg": 1, "settle_timeout_s": 20}):
            with self.assertRaises(ValueError):
                control.validate_view_request(bad)

    def test_relative_moves_add_angles_and_multiply_zoom(self):
        absolute = control.resolve_targets(control.validate_view_request({"pan_deg": 30, "zoom": 1}), STATE)
        self.assertEqual(absolute, {"pan_deg": 30.0, "zoom_ratio": 1.0})
        relative = control.resolve_targets(control.validate_view_request(
            {"pan_deg": -12, "tilt_deg": 5, "zoom": 1.5, "relative": True}), STATE)
        self.assertEqual(relative, {"pan_deg": -2.0, "tilt_deg": 0.0, "zoom_ratio": 3.0})

    def test_arrival_uses_angle_and_zoom_tolerances(self):
        for axis in ("pan_deg", "tilt_deg"):
            for error in (-10.0, -6.0, 6.0, 10.0):
                with self.subTest(axis=axis, error=error):
                    self.assertTrue(control.arrived({axis: error}, {axis: 0.0}))
            for error in (-10.01, 10.01):
                with self.subTest(axis=axis, error=error):
                    self.assertFalse(control.arrived({axis: error}, {axis: 0.0}))
        self.assertTrue(control.arrived({"zoom_ratio": 2.04}, STATE))
        self.assertFalse(control.arrived({"zoom_ratio": 2.06}, STATE))
        self.assertFalse(control.arrived({"tilt_deg": 0.0}, {"tilt_deg": None}))


class FakeState:
    def __init__(self, **values):
        base = dict(connected=True, valid=True, zoom_source="device", last_error="", pan_deg=0.0, tilt_deg=0.0,
                    pan_min_deg=-200.0, pan_max_deg=40.0, tilt_min_deg=-90.0, tilt_max_deg=90.0, zoom_ratio=1.0,
                    zoom_min_ratio=1.0, zoom_max_ratio=4.0, hfov_deg=80.0, pan_writable=True, tilt_writable=True,
                    zoom_writable=True)
        base.update(values)
        self.__dict__.update(base)
        now = time.time_ns()
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=now // 1000000000, nanosec=now % 1000000000))


class FakeFuture:
    def __init__(self, response):
        self.response = response

    def add_done_callback(self, callback):
        callback(self)

    def result(self):
        return self.response


class FakeClient:
    def __init__(self, controller):
        self.controller, self.requests = controller, []

    def service_is_ready(self):
        return True

    def call_async(self, request):
        self.requests.append(request)
        response = SimpleNamespace(success=True, message="accepted", clamped=False,
                                   pan_deg=request.pan_deg, tilt_deg=request.tilt_deg, zoom_ratio=request.zoom_ratio)
        # The gimbal reports arrival a little later, from another thread.
        target = {name: value for name, value in (("pan_deg", request.pan_deg), ("tilt_deg", request.tilt_deg),
                                                   ("zoom_ratio", request.zoom_ratio)) if not math.isnan(value)}
        threading.Timer(0.15, lambda: self.controller._state_cb(FakeState(**target))).start()
        return FakeFuture(response)


class ControllerTests(unittest.TestCase):
    def controller(self):
        made = object.__new__(control.Pocket4Controller)
        made.topic, made.service = "/sensors/pocket4/state", "/sensors/pocket4/set_view"
        made.freshness_ms, made.timeout_ms = 1500.0, 1500.0
        made._node, made._error, made._record, made._subscription = None, None, None, None
        made._lock = threading.Lock()
        made._updated = threading.Condition(made._lock)
        made._client = FakeClient(made)
        return made

    def test_state_reports_angles_ranges_and_errors(self):
        pocket = self.controller()
        self.assertEqual(pocket.state()["error"], "No Pocket 4 state received")
        pocket._state_cb(FakeState(pan_deg=12.345))
        state = pocket.state()
        self.assertTrue(state["ok"])
        self.assertEqual(state["pan_deg"], 12.35)
        self.assertEqual(state["range"]["pan_deg"], [-200.0, 40.0])
        pocket._state_cb(FakeState(connected=False, last_error="device disconnected"))
        self.assertEqual(pocket.state()["error"], "device disconnected")

    def test_set_view_waits_for_the_gimbal_to_arrive(self):
        pocket = self.controller()
        pocket._state_cb(FakeState(pan_deg=10.0))
        if control.SetPocket4View is None:
            control.SetPocket4View = SimpleNamespace(Request=lambda: SimpleNamespace(pan_deg=0.0, tilt_deg=0.0, zoom_ratio=0.0))
        result = pocket.set_view({"pan_deg": 20, "relative": True, "request_id": "r"})
        self.assertTrue(result["ok"] and result["accepted"] and result["arrived"], result)
        self.assertEqual(result["target"], {"pan_deg": 30.0})
        self.assertEqual(result["state"]["pan_deg"], 30.0)
        self.assertTrue(math.isnan(pocket._client.requests[-1].tilt_deg), "untouched axes are sent as NaN")
        self.assertGreaterEqual(result["settled_at_unix_ns"], result["issued_at_unix_ns"])

    def test_set_view_names_axes_that_did_not_move(self):
        pocket = self.controller()
        pocket._state_cb(FakeState(pan_deg=0.0))
        if control.SetPocket4View is None:
            control.SetPocket4View = SimpleNamespace(Request=lambda: SimpleNamespace(pan_deg=0.0, tilt_deg=0.0, zoom_ratio=0.0))

        def stuck_pan(request):
            # The camera accepts pan but the gimbal stays at 0 while tilt arrives.
            threading.Timer(0.1, lambda: pocket._state_cb(FakeState(pan_deg=0.0, tilt_deg=request.tilt_deg))).start()
            return FakeFuture(SimpleNamespace(success=True, message="accepted", clamped=False, pan_deg=request.pan_deg,
                                              tilt_deg=request.tilt_deg, zoom_ratio=request.zoom_ratio))
        pocket._client.call_async = stuck_pan
        result = pocket.set_view({"pan_deg": 20, "tilt_deg": 10, "settle_timeout_s": 0.5})
        self.assertTrue(result["accepted"])
        self.assertFalse(result["arrived"])
        self.assertEqual(result["unreached"], ["pan_deg"])

    def test_set_view_refuses_without_a_fresh_state(self):
        pocket = self.controller()
        result = pocket.set_view({"pan_deg": 20})
        self.assertFalse(result["accepted"])
        self.assertEqual(result["outcome"], "not_sent")
        self.assertEqual(pocket._client.requests, [])


class Backend:
    def __init__(self):
        self.calls = []
        self.frames = 0
        self.settled = time.time_ns()

    def request(self, payload, timeout_ms=0):
        self.calls.append(copy.deepcopy(payload))
        if payload == "lidar_state" or (isinstance(payload, dict) and payload.get("op") == "lidar_state"):
            return {"ok": True, "map_session_id": "m", "pose": {"x": 0, "y": 0, "yaw": 0}}
        if isinstance(payload, dict) and payload.get("op") == "pocket4_view":
            return {"ok": True, "accepted": True, "arrived": True, "target": {"pan_deg": 30.0},
                    "state": {"ok": True, "pan_deg": 30.0}, "issued_at_unix_ns": self.settled - 1,
                    "settled_at_unix_ns": self.settled}
        if payload == "pocket4_state":
            return {"ok": True, "sensor": "pocket4_state", "pan_deg": 30.0}
        if payload in ("pocket4_image", "pocket4_image_hd"):
            self.frames += 1
            # The first frame predates the move; the second is taken after it.
            stamp = self.settled - 10 if self.frames == 1 else self.settled + 10
            return {"ok": True, "fresh": True, "stamp_ns": stamp, "jpeg_width": 640, "jpeg_height": 360,
                    "jpeg_base64": base64.b64encode(b"frame%d" % self.frames).decode(), "mime_type": "image/jpeg",
                    "gimbal": {"ok": True, "pan_deg": 30.0}}
        if isinstance(payload, dict) and payload.get("op") == "archive_information":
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

    async def test_view_tool_returns_only_a_frame_taken_after_the_move(self):
        backend = Backend()
        runtime = RobotRuntime("lidar", request=backend.request)
        data, images = await runtime.pocket4_view({"request_id": "look-left", "pan_deg": 30})
        self.assertTrue(data["accepted"] and data["arrived"], data)
        self.assertTrue(data["image"]["taken_after_move"])
        self.assertEqual(len(images), 1)
        self.assertEqual(images[0]["source"], "pocket4")
        self.assertEqual(base64.b64decode(images[0]["data"]), b"frame2")
        sent = next(call for call in backend.calls if isinstance(call, dict) and call.get("op") == "pocket4_view")
        self.assertEqual(sent, {"op": "pocket4_view", "pan_deg": 30})
        replay, replay_images = await runtime.pocket4_view({"request_id": "look-left", "pan_deg": 30})
        self.assertTrue(replay["replayed"])
        self.assertEqual(replay_images, [])
        conflict, _ = await runtime.pocket4_view({"request_id": "look-left", "pan_deg": 31})
        self.assertEqual(conflict["error"], "request_id_conflict")
        self.assertEqual(sum(isinstance(c, dict) and c.get("op") == "pocket4_view" for c in backend.calls), 1)

    async def test_unreached_target_does_not_return_an_image(self):
        backend = Backend()
        runtime = RobotRuntime("lidar", request=backend.request)
        runtime.rpc = AsyncMock(return_value={"ok": True, "accepted": True, "arrived": False,
                                              "unreached": ["pan_deg"]})
        data, images = await runtime.pocket4_view({"request_id": "stuck", "pan_deg": 30})
        self.assertFalse(data["arrived"])
        self.assertEqual(images, [])
        runtime.rpc.assert_awaited_once()

    async def test_cached_frame_before_arrival_is_not_returned_on_timeout(self):
        backend = Backend()
        runtime = RobotRuntime("lidar", request=backend.request)
        runtime.clock = iter([0.0, 3.0]).__next__
        data, images = await runtime.pocket4_view({"request_id": "old-frame", "pan_deg": 30})
        self.assertFalse(data["image"]["taken_after_move"])
        self.assertFalse(data["image"]["ok"])
        self.assertEqual(images, [])
        self.assertEqual(backend.frames, 1)

    async def test_hd_none_and_invalid_requests(self):
        backend = Backend()
        runtime = RobotRuntime("lidar", request=backend.request)
        data, images = await runtime.pocket4_view({"request_id": "zoom", "zoom": 2, "relative": True, "image": "none"})
        self.assertTrue(data["accepted"])
        self.assertEqual(images, [])
        self.assertNotIn("image", data)
        with self.assertRaisesRegex(ValueError, "at least one"):
            await runtime.pocket4_view({"request_id": "nothing"})

    async def test_observe_sources_return_image_and_gimbal(self):
        backend = Backend()
        runtime = RobotRuntime("lidar", request=backend.request)
        observation, images = await runtime.observation("pocket4_hd")
        self.assertEqual(observation["source"], "pocket4_hd")
        self.assertEqual(observation["gimbal"]["pan_deg"], 30.0)
        self.assertEqual(images[0]["source"], "pocket4_hd")
        self.assertTrue({"pocket4", "pocket4_hd"} <= set(self.sources))

    async def test_model_calls_and_camera_state_use_pocket4(self):
        backend = Backend()
        runtime = RobotRuntime("lidar", request=backend.request)
        state, _ = await runtime.call("robot_observe", {"sources": ["camera_state"]})
        self.assertEqual(state["observations"][0]["sensor"], "pocket4_state")
        self.assertIn("pocket4_state", backend.calls)
        self.assertNotIn("pocket3_state", backend.calls)
        data, images = await runtime.call("set_pocket4_view", {"request_id": "model-left", "pan_deg": 30})
        self.assertTrue(data["arrived"])
        self.assertEqual(images[0]["source"], "pocket4")
        before = len(backend.calls)
        for name, args in (("set_pocket3_control", {"request_id": "disabled", "control": "pan_deg", "value": 0}),
                           ("robot_camera", {"request_id": "disabled", "pan_deg": 0, "tilt_deg": 0, "resolution": "low"}),
                           ("robot_observe", {"sources": ["pocket3"]})):
            result, images = await runtime.call(name, args)
            self.assertFalse(result["ok"])
            self.assertEqual(images, [])
        self.assertEqual(len(backend.calls), before)

    def test_tool_is_available_with_validated_schema(self):
        self.assertIn("set_pocket4_view", self.tools)
        validate("set_pocket4_view", {"request_id": "a", "pan_deg": 1})
        for args in ({"request_id": "a"}, {"request_id": "a", "zoom": 0},
                     {"request_id": "a", "pan_deg": 1, "image": "both"}):
            with self.subTest(args=args), self.assertRaises(Exception):
                validate("set_pocket4_view", args)
        result = compact_codex_result("set_pocket4_view", {"ok": True, "state": {"pan_deg": 3}})
        self.assertEqual(result["state"]["pan_deg"], 3)


if __name__ == "__main__":
    unittest.main()
