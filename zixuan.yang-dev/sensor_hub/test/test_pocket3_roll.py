"""Roll helper identity, freshness and ROS isolation checks; no real devices."""
import ast
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("isolated_pocket3_roll", ROOT / "sensor_hub/pocket3_roll.py")
roll = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(roll)
NOW = 1_800_000_000_000_000_000


def packet(**overrides):
    result = {"version": 1, "roll_raw": -10, "minimum": -30, "maximum": 30,
              "resolution": 1, "info": 3, "usb_bus": 1, "usb_address": 7,
              "host_time_ns": NOW - 10_000_000}
    result.update(overrides)
    return result


def payload(value=None, **overrides):
    return (json.dumps(packet(**overrides) if value is None else value) + "\n").encode()


class TestRollPacket(unittest.TestCase):
    def test_current_native_feedback_preserves_range_and_converts_degrees(self):
        value = roll.parse_roll_packet(payload(), (1, 7), now_ns=NOW)
        self.assertEqual(value["roll_raw"], -10)
        self.assertEqual(value["minimum"], -30)
        self.assertAlmostEqual(value["roll_rad"], math.radians(-10))

    def test_wrong_device_stale_and_future_samples_are_rejected(self):
        cases = [(payload(), (1, 8)),
                 (payload(host_time_ns=NOW - 3_000_000_000), (1, 7)),
                 (payload(host_time_ns=NOW + 100_000_000), (1, 7))]
        for data, identity in cases:
            with self.subTest(identity=identity, payload=data), self.assertRaises(ValueError):
                roll.parse_roll_packet(data, identity, now_ns=NOW)

    def test_malformed_oversized_duplicate_and_incomplete_payloads_are_rejected(self):
        cases = [b"", b"x" * 1025, b"{no json}\n", payload()[:-1], payload() + b"\n",
                 b'{"version":1,"version":1}\n', b"[]\n", payload({"version": 1}), b"\xff\n"]
        for data in cases:
            with self.subTest(payload=data[:40]), self.assertRaises(ValueError):
                roll.parse_roll_packet(data, (1, 7), now_ns=NOW)

    def test_invalid_types_units_and_capabilities_are_rejected(self):
        cases = [{"version": True}, {"version": 2}, {"roll_raw": 1.5}, {"roll_raw": True},
                 {"minimum": -3000}, {"maximum": 3000}, {"resolution": 0},
                 {"resolution": -1}, {"resolution": 100}, {"roll_raw": 31},
                 {"minimum": 20, "maximum": -20}, {"minimum": 0, "maximum": 0},
                 {"info": 2}, {"info": 256}, {"usb_bus": 0}, {"usb_address": 128},
                 {"host_time_ns": 0}, {"host_time_ns": float(NOW)}, {"host_time_ns": True}]
        for overrides in cases:
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                roll.parse_roll_packet(payload(**overrides), (1, 7), now_ns=NOW)

    def test_zero_is_an_actual_measurement_when_the_packet_is_valid(self):
        value = roll.parse_roll_packet(payload(roll_raw=0), (1, 7), now_ns=NOW)
        self.assertEqual(value["roll_rad"], 0.0)


class TestRollReader(unittest.TestCase):
    def setUp(self):
        self.reader = roll.Pocket3RollReader('/dev/video4')

    def test_each_read_reopens_and_checks_live_usb_identity(self):
        with mock.patch.object(roll, 'video_usb_identity', return_value=(1, 7)) as identity, \
                mock.patch.object(roll.time, 'time_ns', return_value=NOW), \
                mock.patch.object(self.reader, '_read_payload', side_effect=[payload(), payload(host_time_ns=NOW - 1)]):
            first, second = self.reader.read(), self.reader.read()
        self.assertLess(first['host_time_ns'], second['host_time_ns'])
        self.assertEqual(identity.call_count, 4)

    def test_replayed_sample_and_usb_change_during_read_are_rejected(self):
        with mock.patch.object(roll, 'video_usb_identity', return_value=(1, 7)), \
                mock.patch.object(roll.time, 'time_ns', return_value=NOW), \
                mock.patch.object(self.reader, '_read_payload', return_value=payload()):
            self.reader.read()
            with self.assertRaisesRegex(ValueError, 'repeated'):
                self.reader.read()
        with mock.patch.object(roll, 'video_usb_identity', side_effect=[(1, 7), (1, 8)]), \
                mock.patch.object(roll.time, 'time_ns', return_value=NOW), \
                mock.patch.object(self.reader, '_read_payload', return_value=payload(host_time_ns=NOW - 1)):
            with self.assertRaisesRegex(ValueError, 'changed'):
                self.reader.read()

    def test_missing_helper_propagates_without_reusing_a_sample(self):
        with mock.patch.object(roll, 'video_usb_identity', return_value=(1, 7)), \
                mock.patch.object(self.reader, '_read_payload', side_effect=FileNotFoundError('/dev/pocket3_roll')):
            with self.assertRaises(FileNotFoundError):
                self.reader.read()
        self.assertEqual(self.reader._last_time_ns, 0)

    def test_character_device_read_is_bounded_and_always_closed(self):
        with mock.patch.object(roll.os, 'open', return_value=41), \
                mock.patch.object(roll.os, 'fstat', return_value=SimpleNamespace(st_mode=0o020444)), \
                mock.patch.object(roll.os, 'read', return_value=payload()) as read, \
                mock.patch.object(roll.os, 'close') as close:
            self.assertEqual(self.reader._read_payload(), payload())
        read.assert_called_once_with(41, 1025)
        close.assert_called_once_with(41)
        with mock.patch.object(roll.os, 'open', return_value=42), \
                mock.patch.object(roll.os, 'fstat', return_value=SimpleNamespace(st_mode=0o100644)), \
                mock.patch.object(roll.os, 'close') as close:
            with self.assertRaisesRegex(ValueError, 'character'):
                self.reader._read_payload()
        close.assert_called_once_with(42)

    def test_sysfs_usb_parent_is_resolved_and_vendor_checked(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            device = root / 'video4/device'
            device.mkdir(parents=True)
            parent = device.parent
            for field, value in {'idVendor': '2ca3', 'idProduct': '0023', 'busnum': '1', 'devnum': '7'}.items():
                (parent / field).write_text(value)
            self.assertEqual(roll.video_usb_identity('/dev/video4', str(root)), (1, 7))
            (parent / 'idProduct').write_text('0b3a')
            with self.assertRaisesRegex(ValueError, 'restricted'):
                roll.video_usb_identity('/dev/video4', str(root))


class FakeMessage:
    def __init__(self):
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id='')


def node_class(clock):
    filename = ROOT / 'sensor_hub/pocket3_node.py'
    tree = ast.parse(filename.read_text(encoding='utf-8'))
    kept = []
    for item in tree.body:
        if isinstance(item, ast.ImportFrom) and item.module == '__future__':
            kept.append(item)
        elif isinstance(item, ast.Assign) and any(isinstance(x, ast.Name) and x.id in {'RAW_TO_RAD', 'CONTROL_NAMES'} for x in item.targets):
            kept.append(item)
        elif isinstance(item, ast.FunctionDef) and item.name in {'_stamp', '_writable'}:
            kept.append(item)
        elif isinstance(item, ast.ClassDef) and item.name == 'Pocket3Node':
            item.bases = [ast.Name(id='object', ctx=ast.Load())]
            item.body = [method for method in item.body if isinstance(method, ast.FunctionDef)
                         and method.name in {'_poll_roll', '_publish_state'}]
            kept.append(item)
    tree.body = kept
    ast.fix_missing_locations(tree)
    env = dict(math=math, time=SimpleNamespace(monotonic=lambda: clock.now, time_ns=lambda: clock.wall),
               Pocket3State=FakeMessage)
    exec(compile(tree, str(filename), 'exec'), env)
    return env['Pocket3Node']


class TestRollNodeIsolation(unittest.TestCase):
    def setUp(self):
        self.clock = SimpleNamespace(now=100.0, wall=NOW)
        self.cls = node_class(self.clock)
        self.messages = []
        self.node = SimpleNamespace(_state_lock=threading.Lock(), _connected=True, _roll_generation=1,
                                    _roll_packet=dict(packet(), roll_rad=math.radians(-10)),
                                    _last_roll_read=99.99, _roll_error='', _state_values={
                                        'pan_absolute': 0, 'tilt_absolute': 0, 'zoom_absolute': 100},
                                    _controls={}, _last_state_read=99.9, _last_state_read_ns=NOW - 100_000_000,
                                    _state_error='', state_timeout=2.0, state_frame_id='pocket3_device_frame',
                                    _stop=threading.Event(), state_pub=SimpleNamespace(publish=self.messages.append))

    def test_roll_is_published_without_changing_existing_validity(self):
        self.cls._publish_state(self.node)
        result = self.messages[-1]
        self.assertTrue(result.valid and result.roll_valid)
        self.assertAlmostEqual(result.roll_rad, math.radians(-10))
        self.assertEqual(result.header.stamp.sec, (NOW - 100_000_000) // 1000000000)
        self.assertFalse(result.zoom_ratio_valid)

    def test_bad_or_stale_roll_does_not_invalidate_pan_tilt_zoom(self):
        for changes in [{'_roll_error': 'helper missing'}, {'_last_roll_read': 90.0},
                        {'_roll_packet': {}}, {'_roll_packet': dict(packet(host_time_ns=NOW - 3_000_000_000), roll_rad=0.0)}]:
            original = {name: getattr(self.node, name) for name in changes}
            for name, value in changes.items():
                setattr(self.node, name, value)
            self.cls._publish_state(self.node)
            result = self.messages[-1]
            self.assertTrue(result.valid and result.pan_valid and result.tilt_valid and result.zoom_valid)
            self.assertFalse(result.roll_valid)
            self.assertTrue(math.isnan(result.roll_rad))
            for name, value in original.items():
                setattr(self.node, name, value)

    def test_helper_failure_clears_roll_packet_without_touching_other_workers(self):
        class Stop:
            count = 0
            def is_set(self):
                return self.count >= 2
            def wait(self, duration):
                self.count += 1
        self.node._stop = Stop()
        self.node.status_poll_hz = 10.0
        self.node._roll_reader = SimpleNamespace(read=mock.Mock(side_effect=[dict(packet(), roll_rad=0.0), OSError('USB lost')]))
        before = dict(self.node._state_values)
        self.cls._poll_roll(self.node)
        self.assertEqual(self.node._state_values, before)
        self.assertEqual(self.node._roll_packet, {})
        self.assertIsNone(self.node._last_roll_read)
        self.assertIn('USB lost', self.node._roll_error)


if __name__ == '__main__':
    unittest.main()
