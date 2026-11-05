"""Offline camera-control contract tests; no ROS executor or hardware is started."""
import concurrent.futures
import json
import math
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from agent_harness import pocket3_control as control


class FakeService:
    class Request:
        def __init__(self):
            self.control = ""
            self.value = 0.0


class FakeClient:
    def __init__(self):
        self.ready = True
        self.requests = []
        self.futures = []
        self.pending = False
        self.failure = None
        self.response = SimpleNamespace(success=True, message="USB command accepted; physical arrival is not confirmed",
                                        applied_value=math.radians(12), current_value=math.radians(10),
                                        feedback_valid=True)

    def service_is_ready(self):
        return self.ready

    def wait_for_service(self, timeout_sec=None):
        return self.ready

    def call_async(self, request):
        if self.failure is not None:
            raise self.failure
        self.requests.append(request)
        future = concurrent.futures.Future()
        self.futures.append(future)
        if not self.pending:
            future.set_result(self.response)
        return future


class FakeNode:
    def __init__(self):
        self.client = FakeClient()
        self.subscriptions = []
        self.clients = []

    def create_subscription(self, message_type, topic, callback, qos, **kwargs):
        result = SimpleNamespace(message_type=message_type, topic=topic, callback=callback, qos=qos)
        self.subscriptions.append(result)
        return result

    def create_client(self, service_type, service, **kwargs):
        self.clients.append((service_type, service))
        return self.client

    def get_logger(self):
        return Mock()

    def destroy_subscription(self, subscription):
        pass

    def destroy_client(self, client):
        pass


def settings(**overrides):
    values = dict(pocket3_state_topic="/sensors/pocket3/state", pocket3_state_freshness_ms=1500.0,
                  pocket3_control_service="/sensors/pocket3/set_control", pocket3_control_timeout_ms=10)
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


class ValidatePocket3ControlTests(unittest.TestCase):
    def test_only_explicit_degree_axes_and_integral_native_zoom_are_accepted(self):
        for payload in ({"control": "pan_deg", "value": -12.5},
                        {"control": "tilt_deg", "value": 0},
                        {"control": "zoom_raw", "value": 125},
                        {"control": "zoom_raw", "value": 125.0, "request_id": "request-1"},
                        {"control": "zoom_ratio", "value": 2.5}):
            with self.subTest(payload=payload):
                normalized = control.validate_control_request(payload)
                self.assertEqual(normalized["control"], payload["control"])
                self.assertEqual(normalized["value"], payload["value"])
                json.dumps(normalized, allow_nan=False)

    def test_invalid_payloads_are_rejected_before_any_ros_operation(self):
        invalid = (None, [], {}, {"control": "pan_deg"}, {"value": 2},
                   {"control": "pan", "value": 2}, {"control": "roll_deg", "value": 2},
                   {"control": "zoom_raw", "value": 100.1},
                   {"control": "pan_deg", "value": True}, {"control": "pan_deg", "value": "10"},
                   {"control": "pan_deg", "value": None}, {"control": "pan_deg", "value": math.nan},
                   {"control": "pan_deg", "value": math.inf}, {"control": "pan_deg", "value": -math.inf},
                   {"control": "pan_deg", "value": 2, "other": 3},
                   {"control": "pan_deg", "value": 2, "request_id": 3})
        for payload in invalid:
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                control.validate_control_request(payload)


class Pocket3ControllerTests(unittest.TestCase):
    def setUp(self):
        self.types = patch.multiple(control, Pocket3State=SimpleNamespace, SetPocket3Control=FakeService)
        self.types.start()
        self.addCleanup(self.types.stop)
        self.node = FakeNode()
        self.controller = control.Pocket3Controller(self.node, settings())

    def receive(self, msg=None):
        self.assertEqual(len(self.node.subscriptions), 1)
        self.node.subscriptions[0].callback(message() if msg is None else msg)

    def assert_json_safe(self, value):
        json.dumps(value, allow_nan=False)

    def test_subscribes_state_and_creates_service_client_without_sending_a_command(self):
        self.assertEqual(self.node.subscriptions[0].topic, "/sensors/pocket3/state")
        self.assertEqual(self.node.clients, [(FakeService, "/sensors/pocket3/set_control")])
        result = self.controller.state()
        self.assertFalse(result["available"])
        self.assertFalse(result["ok"])
        self.assertFalse(result["fresh"])
        self.assertEqual(self.node.client.requests, [])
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
        self.assertEqual(self.node.client.requests, [])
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
                rejected = self.controller.set_control({"control": "pan_deg", "value": 12})
                self.assertFalse(rejected["ok"])
        self.assertEqual(self.node.client.requests, [])

    def test_stale_receive_age_is_rejected_even_when_source_stamp_still_current(self):
        self.receive()
        now = time.monotonic_ns()
        with patch.object(control.time, "monotonic_ns", return_value=now + 3000000000):
            result = self.controller.state()
            self.assertFalse(result["fresh"])
            rejected = self.controller.set_control({"control": "zoom_raw", "value": 121})
        self.assertFalse(rejected["ok"])
        self.assertEqual(self.node.client.requests, [])

    def test_invalid_disconnected_and_nonfinite_state_cannot_authorize_control(self):
        for changes in ({"connected": False}, {"valid": False}, {"pan_valid": False},
                        {"pan_rad": math.nan}, {"pan_min_rad": math.nan}, {"pan_step_rad": 0}):
            with self.subTest(changes=changes):
                self.receive(message(**changes))
                result = self.controller.state()
                self.assert_json_safe(result)
                rejected = self.controller.set_control({"control": "pan_deg", "value": 12})
                self.assertFalse(rejected["ok"])
                self.assert_json_safe(rejected)
        self.assertEqual(self.node.client.requests, [])

    def test_rejects_nonwritable_and_out_of_native_range_without_clamping_or_writes(self):
        for changes, request in (({}, {"control": "pan_deg", "value": 30.01}),
                                 ({}, {"control": "tilt_deg", "value": -15.01}),
                                 ({}, {"control": "zoom_raw", "value": 401}),
                                 ({}, {"control": "zoom_ratio", "value": 4.004}),
                                 ({}, {"control": "zoom_ratio", "value": 0.999}),
                                 ({"zoom_writable": False}, {"control": "zoom_raw", "value": 121}),
                                 ({"pan_writable": False}, {"control": "pan_deg", "value": 12})):
            with self.subTest(changes=changes, request=request):
                self.receive(message(**changes))
                rejected = self.controller.set_control(request)
                self.assertFalse(rejected["ok"])
                self.assertFalse(rejected.get("may_have_applied", False))
                self.assert_json_safe(rejected)
        self.assertEqual(self.node.client.requests, [])

    def test_degree_commands_convert_once_to_radians_and_success_is_not_arrival(self):
        self.receive()
        for name, native, target in (("pan_deg", "pan", 12), ("tilt_deg", "tilt", -8)):
            with self.subTest(control=name):
                self.node.client.response.applied_value = math.radians(target)
                self.node.client.response.current_value = math.radians(target - 0.5)
                before = len(self.node.client.requests)
                result = self.controller.set_control({"control": name, "value": target, "request_id": name})
                self.assertEqual(len(self.node.client.requests), before + 1)
                request = self.node.client.requests[-1]
                self.assertEqual(request.control, native)
                self.assertAlmostEqual(request.value, math.radians(target))
                self.assertTrue(result["ok"] and result["success"] and result["feedback_valid"])
                self.assertAlmostEqual(result["applied_value"], target)
                self.assertAlmostEqual(result["current_value"], target - 0.5)
                self.assertFalse(result["physical_arrival_confirmed"])
                self.assertEqual(result["request_id"], name)
                self.assert_json_safe(result)

    def test_zoom_is_native_integer_without_a_fabricated_multiplier(self):
        self.receive()
        self.node.client.response.applied_value = 123
        self.node.client.response.current_value = 122
        result = self.controller.set_control({"control": "zoom_raw", "value": 123})
        self.assertEqual(len(self.node.client.requests), 1)
        self.assertEqual(self.node.client.requests[0].control, "zoom_raw")
        self.assertEqual(self.node.client.requests[0].value, 123)
        self.assertEqual(result["applied_value"], 123)
        self.assertEqual(result["current_value"], 122)
        self.assertEqual(result["unit"], "native")
        self.assertNotIn("zoom_ratio", result)

    def test_zoom_ratio_converts_to_native_once_and_converts_quantized_feedback_back(self):
        self.receive(message(zoom_step_raw=5))
        self.node.client.response.applied_value = 235
        self.node.client.response.current_value = 230
        result = self.controller.set_control({"control": "zoom_ratio", "value": 2.37})
        self.assertEqual(len(self.node.client.requests), 1)
        request = self.node.client.requests[0]
        self.assertEqual(request.control, "zoom_raw")
        self.assertEqual(request.value, 237)
        self.assertTrue(result["ok"] and result["feedback_valid"])
        self.assertEqual(result["requested_value"], 2.37)
        self.assertEqual(result["applied_value"], 2.35)
        self.assertEqual(result["current_value"], 2.3)
        self.assertEqual(result["applied_native_value"], 235)
        self.assertEqual(result["current_native_value"], 230)
        self.assertEqual(result["unit"], "x")
        self.assertFalse(result["physical_arrival_confirmed"])
        self.assert_json_safe(result)

    def test_unavailable_service_and_rejected_response_do_not_report_success(self):
        self.receive()
        self.node.client.ready = False
        unavailable = self.controller.set_control({"control": "pan_deg", "value": 12})
        self.assertFalse(unavailable["ok"])
        self.assertFalse(unavailable.get("may_have_applied", False))
        self.assertEqual(self.node.client.requests, [])
        self.node.client.ready = True
        self.node.client.response = SimpleNamespace(success=False, message="USB write rejected",
                                                    applied_value=math.nan, current_value=math.nan,
                                                    feedback_valid=False)
        rejected = self.controller.set_control({"control": "pan_deg", "value": 12})
        self.assertFalse(rejected["ok"])
        self.assertFalse(rejected["success"])
        self.assertFalse(rejected["feedback_valid"])
        self.assertIsNone(rejected["current_value"])
        self.assert_json_safe(rejected)
        self.assertEqual(len(self.node.client.requests), 1)

    def test_nonfinite_immediate_feedback_is_null_and_not_reported_valid(self):
        self.receive()
        self.node.client.response.current_value = math.nan
        self.node.client.response.feedback_valid = True
        result = self.controller.set_control({"control": "pan_deg", "value": 12})
        self.assertTrue(result["ok"])
        self.assertFalse(result["feedback_valid"])
        self.assertIsNone(result["current_value"])
        self.assert_json_safe(result)

    def test_service_timeout_is_unknown_and_never_retried(self):
        self.receive()
        self.node.client.pending = True
        started = time.monotonic()
        result = self.controller.set_control({"control": "pan_deg", "value": 12, "request_id": "slow-1"})
        self.assertLess(time.monotonic() - started, 0.5)
        self.assertEqual(len(self.node.client.requests), 1)
        self.assertFalse(result["ok"])
        self.assertFalse(result["success"])
        self.assertEqual(result["outcome"], "unknown")
        self.assertTrue(result["may_have_applied"])
        self.assertFalse(result["physical_arrival_confirmed"])
        self.assertEqual(result["request_id"], "slow-1")
        self.controller.state()
        self.assertEqual(len(self.node.client.requests), 1)
        self.assert_json_safe(result)

    def test_missing_ros_interfaces_remains_observable_without_creating_clients(self):
        node = FakeNode()
        with patch.multiple(control, Pocket3State=None, SetPocket3Control=None):
            controller = control.Pocket3Controller(node, settings())
        result = controller.state()
        self.assertFalse(result["ok"])
        self.assertFalse(result["available"])
        self.assertIn("error", result)
        self.assertEqual(node.clients, [])
        self.assertEqual(node.subscriptions, [])
        self.assertFalse(controller.set_control({"control": "pan_deg", "value": 1})["ok"])
        self.assert_json_safe(result)


if __name__ == "__main__":
    unittest.main()
