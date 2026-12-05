"""Offline tests for the Pocket 3 state subscriber."""
import json
import math
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agent_harness import pocket3_control as control


class FakeNode:
    def __init__(self):
        self.subscriptions = []

    def create_subscription(self, message_type, topic, callback, qos, **kwargs):
        result = SimpleNamespace(message_type=message_type, topic=topic, callback=callback, qos=qos)
        self.subscriptions.append(result)
        return result

    def destroy_subscription(self, subscription):
        self.subscriptions.remove(subscription)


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
        self.controller = control.Pocket3Controller(self.node, settings())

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
        self.assert_json_safe(result)

    def test_state_exposes_degree_ranges_read_only_roll_and_the_confirmed_zoom_mapping(self):
        msg = message()
        self.receive(msg)
        result = self.controller.state()
        self.assertTrue(result["available"] and result["ok"] and result["fresh"])
        self.assertEqual(result["header"]["frame_id"], "pocket3_device_frame")
        self.assertEqual(result["stamp_ns"], msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec)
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


if __name__ == "__main__":
    unittest.main()
