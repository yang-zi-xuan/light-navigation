"""Offline tests for the Pocket 3 state and view adapter."""
from concurrent.futures import Future
from contextlib import contextmanager
import json
import math
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from agent_harness import pocket3_control as control


class FakeNode:
    def __init__(self):
        self.subscriptions = []
        self.clients = []

    def create_subscription(self, message_type, topic, callback, qos, **kwargs):
        result = SimpleNamespace(message_type=message_type, topic=topic, callback=callback, qos=qos)
        self.subscriptions.append(result)
        return result

    def destroy_subscription(self, subscription):
        self.subscriptions.remove(subscription)

    def create_client(self, service_type, name):
        client = Mock()
        client.name = name
        self.clients.append(client)
        return client

    def destroy_client(self, client):
        self.clients.remove(client)


def settings(**overrides):
    values = dict(pocket3_state_topic="/sensors/pocket3/state", pocket3_state_freshness_ms=1500.0)
    values.update(overrides)
    return SimpleNamespace(**values)


def message(**overrides):
    stamp_ns = overrides.pop("stamp_ns", time.time_ns())
    values = dict(
        header=SimpleNamespace(frame_id="pocket3_device_frame",
                               stamp=SimpleNamespace(sec=stamp_ns // 1000000000, nanosec=stamp_ns % 1000000000)),
        angle_reference="device_uncalibrated", timestamp_source="host_receive",
        connected=True, valid=True, pan_valid=True, tilt_valid=True, roll_valid=True,
        zoom_valid=True, zoom_ratio_valid=False,
        pan_rad=math.radians(10), tilt_rad=math.radians(-5), roll_rad=math.radians(0.5),
        zoom_ratio=math.nan, pan_raw=36000, tilt_raw=-18000, zoom_raw=120,
        pan_min_rad=math.radians(-30), pan_max_rad=math.radians(30), pan_step_rad=math.radians(0.1),
        tilt_min_rad=math.radians(-15), tilt_max_rad=math.radians(15), tilt_step_rad=math.radians(0.1),
        zoom_min_raw=100, zoom_max_raw=400, zoom_step_raw=1,
        pan_writable=True, tilt_writable=True, zoom_writable=True, last_error="")
    values.update(overrides)
    return SimpleNamespace(**values)


class Pocket3ControllerTests(unittest.TestCase):
    def setUp(self):
        self.types = patch.object(control, "Pocket3State", SimpleNamespace)
        self.types.start()
        self.addCleanup(self.types.stop)
        self.node = FakeNode()
        with patch.object(control, "SetPocket3Control", None):
            self.controller = control.Pocket3Controller(self.node, settings())

    def enable_control(self, **calibration):
        self.controller.close()
        service_type = patch.object(control, "SetPocket3Control", SimpleNamespace(Request=SimpleNamespace))
        service_type.start()
        self.addCleanup(service_type.stop)
        self.controller = control.Pocket3Controller(self.node, settings(**calibration))
        client, = self.node.clients
        self.assertEqual(client.name, "/sensors/pocket3/set_control")
        return client

    def receive(self, msg=None):
        self.assertEqual(len(self.node.subscriptions), 1)
        self.node.subscriptions[0].callback(message() if msg is None else msg)

    def assert_json_safe(self, value):
        json.dumps(value, allow_nan=False)

    def test_subscribes_state_without_creating_a_service_client(self):
        self.assertEqual(self.node.subscriptions[0].topic, "/sensors/pocket3/state")
        result = self.controller.state()
        self.assertFalse(result["available"])
        self.assertFalse(result["ok"])
        self.assertFalse(result["fresh"])
        self.assertEqual(result["error"], "No Pocket 3 state received")
        self.assertEqual(self.node.clients, [])
        self.assert_json_safe(result)

    def test_state_exposes_degree_ranges_read_only_roll_and_the_confirmed_zoom_mapping(self):
        msg = message()
        self.receive(msg)
        result = self.controller.state()
        self.assertTrue(result["available"] and result["ok"] and result["fresh"])
        self.assertEqual(result["header"]["frame_id"], "pocket3_device_frame")
        self.assertEqual(result["stamp_ns"], msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec)
        self.assertEqual((result["pan_deg"], result["tilt_deg"]), (-10.0, -5.0))
        self.assertEqual(result["range"]["pan_deg"], [-30.0, 30.0])
        self.assertTrue(result["writable"]["pan_deg"])
        for key, value, lo, hi, step, unit in (("pan_deg", 10, -30, 30, 0.1, "deg"),
                                               ("tilt_deg", -5, -15, 15, 0.1, "deg"),
                                               ("zoom_raw", 120, 100, 400, 1, "native"),
                                               ("zoom_ratio", 1.2, 1, 4, 0.01, "x")):
            descriptor = result["controls"][key]
            self.assertAlmostEqual(descriptor["value"], value)
            self.assertAlmostEqual(descriptor["minimum"], lo)
            self.assertAlmostEqual(descriptor["maximum"], hi)
            self.assertAlmostEqual(descriptor["step"], step)
            self.assertEqual(descriptor["unit"], unit)
            self.assertTrue(descriptor["writable"])
        self.assertAlmostEqual(result["roll_deg"], 0.5)
        self.assertNotIn("roll_deg", result["controls"])
        self.assertEqual(result["zoom_ratio"], 1.2)
        self.assertTrue(result["zoom_ratio_valid"])
        self.assertFalse(result["device_zoom_ratio_valid"])
        self.assertEqual(result["zoom_ratio_source"], "native_raw_div_100_user_confirmed")
        self.assertFalse(result["zoom_ratio_calibrated"])
        self.assert_json_safe(result)

    def test_frame_pose_comes_from_capture_bracket_and_keeps_signed_angles(self):
        before = time.time_ns() - 500_000_000
        after = before + 100_000_000
        self.receive(message(stamp_ns=before, pan_rad=math.radians(20), tilt_rad=math.radians(4)))
        self.receive(message(stamp_ns=after, pan_rad=math.radians(20.4), tilt_rad=math.radians(4.2)))
        self.receive(message(stamp_ns=after + 100_000_000, pan_rad=math.radians(-15)))
        pose = self.controller.gimbal_at(before + 50_000_000)
        self.assertAlmostEqual(pose["pan_deg"], -20.2)
        self.assertAlmostEqual(pose["tilt_deg"], 4.1)
        self.assertEqual(pose["zoom_ratio"], 1.2)
        self.assertEqual((pose["gimbal_sample_before_ns"], pose["gimbal_sample_after_ns"]), (before, after))
        self.assertEqual(self.controller.state()["pan_deg"], 15)
        self.assert_json_safe(pose)

    def test_navigation_mount_alignment_must_be_explicit_and_finite(self):
        for configured, expected in (("", None), ("NaN", None), ("0", 0.0), ("-12.3", -12.3)):
            with self.subTest(configured=configured), patch.dict(control.os.environ,
                                                                 {"POCKET3_NAV_MOUNT_YAW_DEG": configured}):
                controller = control.Pocket3Controller(FakeNode(), settings())
                before = time.time_ns() - 500_000_000
                controller._state_cb(message(stamp_ns=before))
                controller._state_cb(message(stamp_ns=before + 100_000_000))
                self.assertEqual(controller.gimbal_at(before + 50_000_000)["mount_yaw_deg"], expected)

    def test_motion_and_large_or_missing_brackets_do_not_get_a_frame_pose(self):
        before = time.time_ns() - 750_000_000
        first = before + 100_000_000
        second = first + 300_000_000
        self.receive(message(stamp_ns=before, pan_rad=0.0))
        self.receive(message(stamp_ns=first, pan_rad=math.radians(10)))
        self.receive(message(stamp_ns=second, pan_rad=math.radians(10)))
        for stamp in (before - 50_000_000, before + 50_000_000,
                      first + 100_000_000, second + 50_000_000):
            with self.subTest(stamp=stamp):
                self.assertIsNone(self.controller.gimbal_at(stamp))

    def test_device_loss_invalidates_history_and_duplicate_stamps_do_not_bracket(self):
        before = time.time_ns() - 500_000_000
        after = before + 100_000_000
        self.receive(message(stamp_ns=before))
        self.receive(message(stamp_ns=before, connected=False))
        self.receive(message(stamp_ns=after))
        self.receive(message(stamp_ns=after))
        self.assertIsNone(self.controller.gimbal_at(before + 50_000_000))
        self.assertIsNone(self.controller.gimbal_at(after))

    def test_old_missing_and_future_source_stamps_cannot_look_fresh_after_receipt(self):
        for stamp in (0, time.time_ns() - 3000000000, time.time_ns() + 3000000000):
            with self.subTest(stamp=stamp):
                self.receive(message(stamp_ns=stamp))
                result = self.controller.state()
                self.assertFalse(result["fresh"])
                self.assertFalse(result["ok"])
                for descriptor in result["controls"].values():
                    self.assertIsNone(descriptor["value"])
                    self.assertFalse(descriptor["writable"])
                self.assert_json_safe(result)

    def test_stale_receive_age_is_rejected_even_when_source_stamp_still_current(self):
        self.receive()
        now = time.monotonic_ns()
        with patch.object(control.time, "monotonic_ns", return_value=now + 3000000000):
            result = self.controller.state()
            self.assertFalse(result["fresh"])

    def test_invalid_disconnected_and_nonfinite_readings(self):
        for changes in ({"connected": False}, {"valid": False}, {"pan_valid": False},
                        {"pan_rad": math.nan}, {"pan_min_rad": math.nan}, {"pan_step_rad": 0}):
            with self.subTest(changes=changes):
                self.receive(message(**changes))
                result = self.controller.state()
                self.assertFalse(result["controls"]["pan_deg"]["writable"])
                self.assert_json_safe(result)

    def test_missing_ros_interfaces_remains_observable_without_creating_clients(self):
        node = FakeNode()
        with patch.object(control, "Pocket3State", None):
            controller = control.Pocket3Controller(node, settings())
        result = controller.state()
        self.assertFalse(result["ok"])
        self.assertFalse(result["available"])
        self.assertIn("error", result)
        self.assertEqual(node.subscriptions, [])
        self.assert_json_safe(result)

    @staticmethod
    def reply(applied=math.nan, readback=math.nan, accepted=True, feedback=True):
        future = Future()
        future.set_result(SimpleNamespace(success=accepted, applied_value=applied, current_value=readback,
                                          feedback_valid=feedback, message="USB reply"))
        return future

    @contextmanager
    def readback_clock(self, initial_pan, updates):
        start_ns = time.time_ns()
        elapsed = 0.0
        pending = list(updates)

        def sleep(seconds):
            nonlocal elapsed
            elapsed += seconds
            while pending and pending[0][0] <= elapsed:
                offset, raw_pan = pending.pop(0)
                self.receive(message(stamp_ns=start_ns + round(offset * 1e9), pan_rad=math.radians(raw_pan)))

        with (patch.object(control.time, "monotonic", side_effect=lambda: elapsed),
              patch.object(control.time, "time_ns", side_effect=lambda: start_ns + round(elapsed * 1e9)),
              patch.object(control.time, "sleep", side_effect=sleep)):
            self.receive(message(pan_rad=math.radians(initial_pan)))
            yield

    def test_view_sends_calibrated_targets_and_reports_native_service_readback(self):
        client = self.enable_control(pocket3_pan_zero_deg=5, pocket3_tilt_sign=-1, pocket3_tilt_zero_deg=2)
        self.receive()
        client.call_async.side_effect = [self.reply(math.radians(20), math.radians(12)),
                                         self.reply(math.radians(7), math.radians(-5)),
                                         self.reply(200, 120)]
        with patch.object(self.controller, "_wait_for_axis_settle", return_value=-15):
            result = self.controller.set_view({"pan_delta_deg": -10, "tilt_deg": -5, "zoom_ratio": 2.0})
        self.assertTrue(result["accepted"])
        self.assertEqual(result["initial_pan_deg"], -5)
        self.assertEqual(result["requested_pan_delta_deg"], -10)
        sent = [call.args[0] for call in client.call_async.call_args_list]
        self.assertEqual([request.control for request in sent], ["pan", "tilt", "zoom_raw"])
        self.assertAlmostEqual(sent[0].value, math.radians(20))
        self.assertAlmostEqual(sent[1].value, math.radians(7))
        self.assertEqual(sent[2].value, 200)
        self.assertEqual(result["targets_sent"], {"pan_deg": -15, "tilt_deg": -5, "zoom_ratio": 2.0})
        self.assertEqual(result["axes"]["pan_deg"]["readback"], -7)
        self.assertEqual(result["axes"]["tilt_deg"]["readback"], 7)
        self.assertEqual(result["axes"]["zoom_ratio"]["readback"], 1.2)
        self.assertFalse(result["physical_arrival_confirmed"])
        self.assertEqual(result["camera_state"]["controls"]["pan_deg"]["value"], 10)
        self.assert_json_safe(result)

    def test_combined_angles_send_tilt_after_distinct_near_target_pan_samples(self):
        client = self.enable_control()
        sent = []

        def respond(request):
            sent.append(request.control)
            if request.control == "pan":
                return self.reply(math.radians(-5), 0)
            self.assertEqual(request.control, "tilt")
            self.assertGreaterEqual(time.monotonic(), 0.4)
            return self.reply(request.value)

        client.call_async.side_effect = respond
        updates = [(0.1, -5), (0.2, -3), (0.3, -4.8), (0.5, -5)]
        with self.readback_clock(initial_pan=-5, updates=updates):
            result = self.controller.set_view({"pan_deg": 5, "tilt_delta_deg": 5})
        self.assertEqual(sent, ["pan", "tilt"])
        self.assertTrue(result["accepted"])
        self.assertTrue(result["axes"]["pan_deg"]["settled"])
        self.assertEqual(result["axes"]["pan_deg"]["settled_readback"], 5)
        self.assertFalse(result["physical_arrival_confirmed"])

    def test_single_near_target_sample_does_not_release_tilt(self):
        client = self.enable_control()
        client.call_async.return_value = self.reply(math.radians(-5), math.radians(-5))
        with self.readback_clock(initial_pan=-5, updates=[(0.1, -5)]):
            result = self.controller.set_view({"pan_deg": 5, "tilt_delta_deg": 5})
        self.assertEqual(result["error"], "pocket3_pan_not_settled")
        self.assertTrue(result["partial"])
        self.assertFalse(result["axes"]["pan_deg"]["settled"])
        self.assertEqual(result["axes"]["tilt_deg"]["outcome"], "not_sent")
        self.assertIn("Pan did not settle", result["axes"]["tilt_deg"]["message"])
        client.call_async.assert_called_once()

    def test_pan_with_zoom_does_not_wait_for_position_feedback(self):
        client = self.enable_control()
        self.receive()
        client.call_async.side_effect = [self.reply(math.radians(-5), 0), self.reply(200, 120)]
        with patch.object(self.controller, "_wait_for_axis_settle") as settle:
            result = self.controller.set_view({"pan_deg": 5, "zoom_ratio": 2})
        self.assertTrue(result["accepted"])
        settle.assert_not_called()

    def test_relative_tilt_clamps_and_reports_partial_service_rejection(self):
        client = self.enable_control()
        self.receive()
        client.call_async.side_effect = [self.reply(accepted=False, feedback=False),
                                         self.reply(math.radians(-15), feedback=False)]
        result = self.controller.set_view({"pan_deg": 1, "tilt_delta_deg": -20})
        self.assertFalse(result["accepted"])
        self.assertTrue(result["partial"])
        self.assertTrue(result["clamped"])
        self.assertEqual(result["initial_tilt_deg"], -5)
        self.assertEqual(result["requested_tilt_delta_deg"], -20)
        self.assertEqual(result["targets_sent"]["tilt_deg"], -15)
        self.assertEqual(result["axes"]["pan_deg"]["outcome"], "rejected")
        self.assertEqual(result["axes"]["tilt_deg"]["outcome"], "accepted")
        self.assertIsNone(result["axes"]["tilt_deg"]["readback"])
        self.assert_json_safe(result)

    def test_view_rejects_conflicts_unsupported_axes_and_stale_state_without_writing(self):
        client = self.enable_control(pocket3_pan_sign=0)
        self.receive()
        self.assertEqual(self.controller.set_view({"pan_delta_deg": 5})["error"], "pocket3_axis_unavailable")
        self.assertEqual(self.controller.set_view({"tilt_deg": 0, "tilt_delta_deg": 5})["error"],
                         "invalid_pocket3_targets")
        self.receive(message(tilt_writable=False))
        self.assertEqual(self.controller.set_view({"tilt_delta_deg": 5})["error"], "pocket3_axis_unavailable")
        self.receive(message(stamp_ns=0))
        self.assertEqual(self.controller.set_view({"tilt_delta_deg": 5})["error"], "pocket3_unavailable")
        client.call_async.assert_not_called()

    def test_unknown_write_outcome_does_not_send_another_axis(self):
        client = self.enable_control()
        self.receive()
        client.call_async.side_effect = RuntimeError("ROS service response unavailable")
        result = self.controller.set_view({"pan_delta_deg": 5, "tilt_delta_deg": 5})
        self.assertTrue(result["command_outcome_unknown"])
        self.assertEqual(result["axes"]["pan_deg"]["outcome"], "unknown")
        self.assertEqual(result["axes"]["tilt_deg"]["outcome"], "not_sent")
        client.call_async.assert_called_once()


if __name__ == "__main__":
    unittest.main()
