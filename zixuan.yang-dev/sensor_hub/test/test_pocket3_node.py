"""Control, freshness and cleanup regressions without ROS or camera hardware."""
import ast
from array import array
from collections import deque
from copy import deepcopy
import math
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest


SOURCE = Path(__file__).resolve().parents[1] / "sensor_hub/pocket3_node.py"


class FakeMessage:
    def __init__(self):
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
        self.k = [0.0] * 9


class FakeFrame:
    shape = (1, 2, 3)

    def __init__(self, pixels):
        self.pixels = pixels

    def tobytes(self):
        return self.pixels


class FakeDevice:
    def __init__(self):
        self.controls = {
            "pan_absolute": {"minimum": -360000, "maximum": 360000, "step": 3600,
                             "flags": 0, "type": 1, "value": -3960},
            "tilt_absolute": {"minimum": -324000, "maximum": 324000, "step": 3600,
                              "flags": 0, "type": 1, "value": -12960},
            "zoom_absolute": {"minimum": 100, "maximum": 400, "step": 1,
                              "flags": 0, "type": 1, "value": 100},
        }
        self.writes = []
        self.target_returned = 3600
        self.feedback_error = None
        self.close_error = None
        self.close_count = 0

    def describe_controls(self):
        return deepcopy(self.controls)

    def set_control(self, name, value):
        self.writes.append((name, value))
        return self.target_returned

    def get_control(self, name):
        if self.feedback_error:
            raise self.feedback_error
        return self.controls[name]["value"]

    def close(self):
        self.close_count += 1
        if self.close_error:
            raise self.close_error


def load_node_methods(clock, closed):
    """Load the actual methods, replacing only external ROS/I/O boundaries."""
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    kept = []
    for item in tree.body:
        if isinstance(item, ast.ImportFrom) and item.module == "__future__":
            kept.append(item)
        elif isinstance(item, ast.Assign):
            if any(isinstance(target, ast.Name) and target.id in {"RAW_TO_RAD", "CONTROL_NAMES"}
                   for target in item.targets):
                kept.append(item)
        elif isinstance(item, ast.FunctionDef) and item.name in {"_stamp", "_writable"}:
            kept.append(item)
        elif isinstance(item, ast.ClassDef) and item.name == "Pocket3Node":
            item.bases = [ast.Name(id="object", ctx=ast.Load())]
            item.body = [method for method in item.body if isinstance(method, ast.FunctionDef)
                         and method.name in {"_set_control", "_publish_state", "_publish_latest", "_close_session"}]
            kept.append(item)
    tree.body = kept
    ast.fix_missing_locations(tree)
    env = dict(math=math, array=array,
               time=SimpleNamespace(monotonic=lambda: clock.now, time_ns=lambda: clock.wall_ns),
               os=SimpleNamespace(close=closed.append),
               np=SimpleNamespace(ascontiguousarray=lambda frame: frame),
               Image=FakeMessage, CameraInfo=FakeMessage, Pocket3State=FakeMessage)
    exec(compile(tree, str(SOURCE), "exec"), env)
    return env["Pocket3Node"], env["RAW_TO_RAD"]


class TestPocket3Node(unittest.TestCase):
    def setUp(self):
        self.clock = SimpleNamespace(now=100.0, wall_ns=1_800_000_000_000_000_000)
        self.closed, self.images, self.infos, self.states, self.warnings = [], [], [], [], []
        self.cls, self.raw_to_rad = load_node_methods(self.clock, self.closed)
        self.device = FakeDevice()
        self.node = SimpleNamespace(
            _stop=threading.Event(), _reconnect=threading.Event(),
            _state_lock=threading.Lock(), _device_lock=threading.Lock(), _device=self.device,
            _controls=self.device.describe_controls(),
            _state_values={name: spec["value"] for name, spec in self.device.controls.items()},
            _connected=True, _state_error="", _image_error="", _control_command_count=0, _last_command="",
            _last_state_read=99.9, _last_state_read_ns=123_000_000_456,
            state_timeout=2.0, frame_timeout=2.0, state_frame_id="pocket3_device_frame",
            _latest_frame=None, _published_sequence=0, _published_count=0,
            _last_publish=None, _last_publish_timestamp_ns=None, _publish_times=deque(maxlen=90),
            width=2, height=1, frame_id="pocket3_camera_optical_frame",
            image_pub=SimpleNamespace(publish=self.images.append),
            info_pub=SimpleNamespace(publish=self.infos.append),
            state_pub=SimpleNamespace(publish=self.states.append),
            get_logger=lambda: SimpleNamespace(warning=self.warnings.append),
        )

    def request(self, control, value):
        return self.cls._set_control(self.node, SimpleNamespace(control=control, value=value), SimpleNamespace())

    def test_invalid_requests_never_write_the_device(self):
        for control, value in [("roll", 0.0), ("pan", float("nan")),
                               ("tilt", float("inf")), ("pan", -float("inf")),
                               ("zoom_raw", 120.5), ("pan", 10.0)]:
            with self.subTest(control=control, value=value):
                response = self.request(control, value)
                self.assertFalse(response.success)
                self.assertFalse(response.feedback_valid)
                self.assertTrue(math.isnan(response.applied_value))
        self.assertEqual(self.device.writes, [])
        self.assertEqual(self.node._control_command_count, 0)

    def test_accepted_target_and_device_feedback_remain_distinct(self):
        response = self.request("pan", 5040 * self.raw_to_rad)
        self.assertTrue(response.success and response.feedback_valid)
        self.assertEqual(self.device.writes, [("pan_absolute", 5040)])
        self.assertAlmostEqual(response.applied_value, 3600 * self.raw_to_rad)
        self.assertAlmostEqual(response.current_value, -3960 * self.raw_to_rad)
        self.assertNotEqual(response.applied_value, response.current_value)
        self.assertEqual(self.node._control_command_count, 1)

    def test_immediate_feedback_failure_does_not_undo_write_acceptance(self):
        self.device.feedback_error = OSError("readback disconnected")
        response = self.request("pan", 0.0)
        self.assertTrue(response.success)
        self.assertFalse(response.feedback_valid)
        self.assertTrue(math.isnan(response.current_value))
        self.assertAlmostEqual(response.applied_value, 3600 * self.raw_to_rad)
        self.assertIn("feedback unavailable", response.message)
        self.assertEqual(len(self.device.writes), 1)

    def test_stop_while_waiting_for_device_lock_prevents_a_late_write(self):
        stop = self.node._stop

        class StopOnAcquire:
            def __enter__(self):
                stop.set()

            def __exit__(self, *unused):
                pass

        self.node._device_lock = StopOnAcquire()
        response = self.request("pan", 0.0)
        self.assertFalse(response.success)
        self.assertIn("stopping", response.message)
        self.assertEqual(self.device.writes, [])

    def test_stale_state_keeps_last_read_time_and_marks_measurements_invalid(self):
        self.clock.now = 103.0
        self.cls._publish_state(self.node)
        state = self.states[-1]
        self.assertEqual((state.header.stamp.sec, state.header.stamp.nanosec), (123, 456))
        self.assertFalse(state.valid or state.pan_valid or state.tilt_valid or state.zoom_valid)
        self.assertTrue(math.isnan(state.pan_rad) and math.isnan(state.tilt_rad))
        self.assertFalse(state.pan_writable or state.tilt_writable or state.zoom_writable)
        self.assertIn("stale", state.last_error)

    def test_disconnect_invalidates_cached_controls_and_writability(self):
        self.node._connected = False
        self.cls._publish_state(self.node)
        state = self.states[-1]
        self.assertFalse(state.connected or state.valid)
        self.assertFalse(state.pan_writable or state.tilt_writable or state.zoom_writable)
        self.assertEqual((state.header.stamp.sec, state.header.stamp.nanosec), (123, 456))

    def test_fresh_pan_tilt_zoom_do_not_invent_roll_or_a_calibrated_ratio(self):
        self.cls._publish_state(self.node)
        state = self.states[-1]
        self.assertTrue(state.valid and state.pan_valid and state.tilt_valid and state.zoom_valid)
        self.assertAlmostEqual(state.pan_rad, -3960 * self.raw_to_rad)
        self.assertEqual(state.zoom_raw, 100)
        self.assertFalse(state.roll_valid or state.zoom_ratio_valid)
        self.assertTrue(math.isnan(state.roll_rad) and math.isnan(state.zoom_ratio))
        self.assertEqual(state.angle_reference, "device_uncalibrated")
        self.assertEqual(state.timestamp_source, "host_receive")

    def test_publisher_takes_latest_frame_once_and_preserves_capture_stamp(self):
        self.node._latest_frame = (4, 456_000_000_789, 99.99, FakeFrame(b"abcdef"))
        self.cls._publish_latest(self.node)
        self.cls._publish_latest(self.node)
        self.assertEqual(len(self.images), 1)
        self.assertEqual(self.node._published_sequence, 4)
        self.assertEqual(bytes(self.images[0].data), b"abcdef")
        self.assertEqual((self.images[0].header.stamp.sec, self.images[0].header.stamp.nanosec), (456, 789))
        self.assertEqual(self.images[0].header, self.infos[0].header)
        self.node._latest_frame = (9, 457_000_000_123, 99.999, FakeFrame(b"ghijkl"))
        self.cls._publish_latest(self.node)
        self.assertEqual(len(self.images), 2)
        self.assertEqual(self.node._published_sequence, 9)
        self.assertEqual(bytes(self.images[-1].data), b"ghijkl")
        self.assertEqual(self.node._published_count, 2)

    def test_stale_frame_is_not_republished_with_a_new_timestamp(self):
        self.node._latest_frame = (7, 456_000_000_789, 90.0, FakeFrame(b"abcdef"))
        self.cls._publish_latest(self.node)
        self.assertEqual(self.images, [])
        self.assertEqual(self.infos, [])
        self.assertEqual(self.node._published_sequence, 0)
        self.assertTrue(self.node._reconnect.is_set())

    def test_cleanup_releases_ownership_and_clears_connected_after_release_errors(self):
        self.node._latest_frame = (1, 123, 99.0, FakeFrame(b"abcdef"))
        self.device.close_error = OSError("control close failed")

        def failed_release():
            raise OSError("video release failed")

        self.cls._close_session(self.node, SimpleNamespace(release=failed_release), self.device, 73)
        self.assertEqual(self.closed, [73])
        self.assertEqual(self.device.close_count, 1)
        self.assertIsNone(self.node._device)
        self.assertIsNone(self.node._latest_frame)
        self.assertFalse(self.node._connected)
        self.assertEqual(self.node._state_error, "device disconnected")
        self.assertIn("video release", self.node._image_error)
        self.assertIn("control close", self.node._image_error)
        self.cls._publish_state(self.node)
        self.assertFalse(self.states[-1].valid)


if __name__ == "__main__":
    unittest.main()
