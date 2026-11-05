"""Latest-frame low-rate channels and independent health, without hardware."""
import ast
from array import array
from collections import deque
import hashlib
import json
import math
import os
from pathlib import Path
import threading
from types import SimpleNamespace
import unittest

try:
    import cv2 as real_cv2
    import numpy as real_np
except ImportError:
    real_cv2 = real_np = None


ROOT = Path(__file__).resolve().parents[1]


class Message:
    def __init__(self):
        self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
        self.k = [0.0] * 9


class Frame:
    dtype = "uint8"

    def __init__(self, width, height, pixels):
        self.shape = (height, width, 3)
        self.pixels = bytes(pixels)

    def tobytes(self):
        return self.pixels

    def copy(self):
        return Frame(self.shape[1], self.shape[0], self.pixels)


def frame():
    pixels = bytes(y * 20 + x * 4 + c * 4 for y in range(2) for x in range(4) for c in range(3))
    if real_np is not None:
        return real_np.frombuffer(pixels, dtype=real_np.uint8).reshape((2, 4, 3)).copy()
    return Frame(4, 2, pixels)


class Capture:
    def __init__(self, cv):
        self.cv, self.props = cv, {}

    def isOpened(self):
        return True

    def set(self, prop, value):
        self.props[prop] = value
        return True

    def get(self, prop):
        return self.props.get(prop, 0)

    def read(self):
        self.cv.read_count += 1
        self.cv.on_read()
        return True, frame()

    def release(self):
        self.cv.release_count += 1


class Cv:
    CAP_V4L2 = 200
    CAP_PROP_FOURCC = 1
    CAP_PROP_FRAME_WIDTH = 2
    CAP_PROP_FRAME_HEIGHT = 3
    CAP_PROP_FPS = 4
    CAP_PROP_BUFFERSIZE = 5
    INTER_AREA = 3

    def __init__(self):
        self.resize_calls = []
        self.resize_error_sizes = set()
        self.capture_count = self.read_count = self.release_count = 0
        self.on_read = lambda: None

    def setNumThreads(self, unused):
        pass

    def VideoWriter_fourcc(self, *unused):
        return 1234

    def VideoCapture(self, *unused):
        self.capture_count += 1
        return Capture(self)

    def resize(self, source, size, interpolation):
        self.resize_calls.append((source, size, interpolation))
        if size in self.resize_error_sizes:
            raise RuntimeError("resize unavailable")
        if real_cv2 is not None:
            return real_cv2.resize(source, size, interpolation=real_cv2.INTER_AREA)
        # Local dependency-free boundary. Native tests exercise real OpenCV.
        width, height = size
        source_height, source_width = source.shape[:2]
        dx, dy = source_width // width, source_height // height
        pixels = []
        for y in range(height):
            for x in range(width):
                for c in range(3):
                    values = [source.pixels[((y * dy + yy) * source_width + x * dx + xx) * 3 + c]
                              for yy in range(dy) for xx in range(dx)]
                    pixels.append(round(sum(values) / len(values)))
        return Frame(width, height, pixels)


class Publisher:
    def __init__(self):
        self.messages = []
        self.error = None

    def publish(self, message):
        if self.error:
            raise self.error
        self.messages.append(message)


def load_node(clock, config=None):
    """Keep actual node logic; replace only ROS, clocks and hardware boundaries."""
    cv = Cv()
    closed = []

    class Node:
        def __init__(self, *unused):
            self.publishers, self.timers, self.warnings = {}, [], []

        def create_publisher(self, cls, topic, qos):
            publisher = Publisher()
            self.publishers[topic] = publisher
            return publisher

        def create_service(self, *args, **kwargs):
            return SimpleNamespace()

        def create_timer(self, period, callback, **kwargs):
            timer = SimpleNamespace(period=period, callback=callback, cancel=lambda: None)
            self.timers.append(timer)
            return timer

        def get_logger(self):
            return SimpleNamespace(warning=self.warnings.append)

        def destroy_node(self):
            return True

    class Thread:
        def __init__(self, **kwargs):
            self.target = kwargs["target"]
            self.started = False

        def start(self):
            self.started = True

        def is_alive(self):
            return False

    class Status:
        def __init__(self, *args):
            self.calls = []

        def set(self, *args):
            self.calls.append(args)

        def publish(self):
            pass

    class Device:
        closes = 0

        def __init__(self, *args):
            pass

        def open(self):
            return self

        def describe_controls(self):
            return {}

        def close(self):
            Device.closes += 1

    tree = ast.parse((ROOT / "sensor_hub/pocket3_node.py").read_text(encoding="utf-8"))
    tree.body = [item for item in tree.body if (
        isinstance(item, ast.ImportFrom) and item.module == "__future__"
        or isinstance(item, ast.Assign)
        or isinstance(item, ast.FunctionDef) and item.name != "main"
        or isinstance(item, ast.ClassDef) and item.name == "Pocket3Node")]
    np = real_np if real_np is not None else SimpleNamespace(
        uint8="uint8", ascontiguousarray=lambda value, **kwargs: value)
    get_section = lambda value, key: value.get(key, {}) if isinstance(value, dict) else {}
    selected = lambda value: {key: spec for key, spec in value.get("streams", {}).items() if spec.get("enabled", True)}
    env = dict(Node=Node, Optional=object, cv2=cv, np=np, math=math, array=array, deque=deque,
               hashlib=hashlib,
               os=SimpleNamespace(path=os.path, close=closed.append),
               threading=SimpleNamespace(Event=threading.Event, Lock=threading.Lock, Thread=Thread),
               time=SimpleNamespace(monotonic=lambda: clock.now, time_ns=lambda: clock.wall_ns),
               Image=Message, CameraInfo=Message, Pocket3State=Message, SetPocket3Control=object,
               Pocket3Device=Device, Pocket3RollReader=lambda *args, **kwargs: object(),
               MutuallyExclusiveCallbackGroup=lambda: object(), StatusPublisher=Status,
               DiagnosticStatus=SimpleNamespace(OK=0, WARN=1, ERROR=2),
               declare_config=lambda *args: config or {}, active_streams=selected,
               get_section=get_section, qos_profile=lambda value: value,
               status_values=lambda **kwargs: kwargs)
    exec(compile(tree, str(ROOT / "sensor_hub/pocket3_node.py"), "exec"), env)
    return env["Pocket3Node"], cv, closed, Device


class TestLowrateFrameHandoff(unittest.TestCase):
    def setUp(self):
        self.clock = SimpleNamespace(now=100.0, wall_ns=1_800_000_000_000_000_000)
        self.cls, self.cv, unused, self.device = load_node(self.clock)
        self.node = SimpleNamespace(
            _stop=threading.Event(), _reconnect=threading.Event(), _state_lock=threading.Lock(),
            _latest_frame=None, frame_timeout=2.0, frame_id="pocket3_camera_optical_frame",
            hd_enabled=True, low_enabled=True, hd_width=4, hd_height=2, low_width=2, low_height=1,
            hd_publish_fps=1.0, low_publish_fps=1.0,
            hd_image_pub=Publisher(), hd_info_pub=Publisher(), low_image_pub=Publisher(), low_info_pub=Publisher())
        for prefix in ("hd", "low"):
            for name in ("published_sequence", "published_count"):
                setattr(self.node, "_" + prefix + "_" + name, 0)
            for name in ("last_publish", "last_publish_timestamp_ns", "next_publish"):
                setattr(self.node, "_" + prefix + "_" + name, None)
            setattr(self.node, "_" + prefix + "_image_error", "")

    def latest(self, sequence, stamp=123_000_000_456, age=0.01):
        self.node._latest_frame = (sequence, stamp, self.clock.now - age, frame())

    def publish(self):
        self.cls._publish_lowrate(self.node)

    def test_same_frame_and_stamp_produce_original_hd_and_area_downsampled_low(self):
        self.latest(7)
        source = self.node._latest_frame[3].tobytes()
        self.publish()
        hd, low = self.node.hd_image_pub.messages[0], self.node.low_image_pub.messages[0]
        self.assertEqual(bytes(hd.data), source)
        self.assertEqual(bytes(low.data), bytes([12, 16, 20, 20, 24, 28]))
        self.assertEqual((hd.width, hd.height, hd.step), (4, 2, 12))
        self.assertEqual((low.width, low.height, low.step), (2, 1, 6))
        self.assertEqual(hd.header, low.header)
        self.assertEqual((hd.header.stamp.sec, hd.header.stamp.nanosec), (123, 456))
        self.assertEqual(hd.header, self.node.hd_info_pub.messages[0].header)
        self.assertEqual(low.header, self.node.low_info_pub.messages[0].header)
        self.assertEqual((hd.encoding, low.encoding), ("bgr8", "bgr8"))
        self.assertEqual(self.node._hd_published_sequence, 7)
        self.assertEqual(self.node._low_published_sequence, 7)

    def test_due_time_uses_latest_source_and_skips_intermediate_frames(self):
        self.latest(1)
        self.publish()
        self.clock.now = 100.25
        self.latest(2)
        self.publish()
        self.assertEqual(len(self.node.hd_image_pub.messages), 1)
        self.clock.now = 101.0
        self.latest(30, stamp=456_000_000_789)
        self.publish()
        self.assertEqual(len(self.node.hd_image_pub.messages), 2)
        self.assertEqual(self.node._hd_published_sequence, 30)
        self.assertEqual(self.node._low_published_sequence, 30)
        self.assertEqual((self.node.low_image_pub.messages[-1].header.stamp.sec,
                          self.node.low_image_pub.messages[-1].header.stamp.nanosec), (456, 789))

    def test_same_source_sequence_is_never_republished_when_next_slot_arrives(self):
        self.latest(5)
        self.publish()
        self.clock.now = 101.0
        self.publish()
        self.assertEqual(self.node._hd_published_count, 1)
        self.assertEqual(self.node._low_published_count, 1)

    def test_stale_source_cannot_be_retimestamped_as_fresh_lowrate_output(self):
        self.latest(5, age=3.0)
        self.publish()
        self.assertFalse(self.node.hd_image_pub.messages or self.node.low_image_pub.messages)
        self.assertTrue(self.node._reconnect.is_set())

    def test_independent_rates_do_not_force_low_channel_to_hd_rate(self):
        self.node.low_publish_fps = 2.0
        self.latest(1)
        self.publish()
        self.clock.now = 100.5
        self.latest(15)
        self.publish()
        self.assertEqual(self.node._hd_published_count, 1)
        self.assertEqual(self.node._low_published_count, 2)
        self.clock.now = 101.0
        self.latest(30)
        self.publish()
        self.assertEqual(self.node._hd_published_count, 2)
        self.assertEqual(self.node._low_published_count, 3)

    def test_late_timer_publishes_once_and_skips_missed_slots(self):
        self.latest(1)
        self.publish()
        self.clock.now = 105.25
        self.latest(151)
        self.publish()
        self.publish()
        self.assertEqual(self.node._hd_published_count, 2)
        self.assertEqual(self.node._low_published_count, 2)
        self.assertGreater(self.node._hd_next_publish, self.clock.now)

    def test_disabled_channel_never_publishes_or_advances_its_metadata(self):
        self.node.hd_enabled = False
        self.latest(4)
        self.publish()
        self.assertFalse(self.node.hd_image_pub.messages)
        self.assertEqual(self.node._hd_published_count, 0)
        self.assertIsNone(self.node._hd_last_publish_timestamp_ns)
        self.assertEqual(self.node._low_published_count, 1)

    def test_one_channel_publish_failure_does_not_advance_it_or_block_peer(self):
        self.node.hd_image_pub.error = RuntimeError("HD subscriber transport failed")
        self.latest(9)
        self.publish()
        self.assertEqual(self.node._hd_published_count, 0)
        self.assertIn("failed", self.node._hd_image_error)
        self.assertEqual(self.node._low_published_count, 1)

    def test_one_channel_resize_failure_is_isolated_from_its_peer(self):
        self.node.hd_width, self.node.hd_height = 2, 2
        self.cv.resize_error_sizes.add((2, 2))
        self.latest(9)
        self.publish()
        self.assertEqual(self.node._hd_published_count, 0)
        self.assertEqual(self.node._low_published_count, 1)
        self.assertIn("resize", self.node._hd_image_error)


class TestLowrateSwitches(unittest.TestCase):
    def make_node(self, enabled):
        clock = SimpleNamespace(now=100.0, wall_ns=1_800_000_000_000_000_000)
        config = {"pocket3": {"capture_width": 4, "capture_height": 2, "width": 4, "height": 2,
                               "hd_width": 4, "hd_height": 2, "low_width": 2, "low_height": 1},
                  "streams": {name: {"enabled": name in enabled} for name in
                              ["pocket3_image", "pocket3_image_hd", "pocket3_image_low", "pocket3_state"]}}
        cls, cv, closed, device = load_node(clock, config)
        return cls(None), cv, closed, device

    def test_raw_can_be_disabled_while_either_lowrate_channel_keeps_capture_enabled(self):
        for enabled in [{"pocket3_image_hd"}, {"pocket3_image_low"}, {"pocket3_image_hd", "pocket3_image_low"}]:
            with self.subTest(enabled=enabled):
                node, cv, closed, device = self.make_node(enabled)
                self.assertFalse(node.raw_enabled)
                self.assertTrue(node.image_enabled)
                self.assertIsNone(node.image_pub)
                self.assertIsNone(node._image_timer)
                self.assertIsNotNone(node._lowrate_timer)

    def test_state_only_mode_opens_no_video_publisher_or_image_timer(self):
        node, cv, closed, device = self.make_node({"pocket3_state"})
        self.assertFalse(node.image_enabled)
        self.assertIsNone(node.image_pub)
        self.assertIsNone(node.hd_image_pub)
        self.assertIsNone(node.low_image_pub)
        self.assertIsNone(node._image_timer)
        self.assertIsNone(node._lowrate_timer)

    def test_three_channels_share_one_video_capture_session(self):
        node, cv, closed, device = self.make_node({"pocket3_image", "pocket3_image_hd", "pocket3_image_low"})
        node._lock_device = lambda: 73
        cv.on_read = node._stop.set
        node._capture_loop()
        self.assertEqual(cv.capture_count, 1)
        self.assertEqual(cv.read_count, 1)
        self.assertEqual(cv.release_count, 1)
        self.assertEqual(closed, [73])
        self.assertEqual(device.closes, 1)
        self.assertEqual(node._captured_count, 1)


class TestLowrateIndependentSupervision(unittest.TestCase):
    def test_fresh_hd_cannot_hide_missing_or_stale_low_resolution_channel(self):
        source = ROOT / "sensor_hub/supervisor_node.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        cls = next(item for item in tree.body if isinstance(item, ast.ClassDef) and item.name == "SupervisorNode")
        cls.bases = [ast.Name(id="object", ctx=ast.Load())]
        cls.body = [item for item in cls.body if isinstance(item, ast.FunctionDef)
                    and item.name in {"_on_camera_status", "_on_pocket3_status", "_check"}]
        tree.body = [item for item in tree.body if isinstance(item, ast.ImportFrom) and item.module == "__future__"] + [cls]
        ast.fix_missing_locations(tree)
        clock = SimpleNamespace(now=100.0, wall_ns=1_800_000_000_000_000_000)
        env = dict(json=json, math=math, DiagnosticStatus=SimpleNamespace(OK=0, WARN=1, ERROR=2),
                   time=SimpleNamespace(monotonic=lambda: clock.now, time_ns=lambda: clock.wall_ns))
        exec(compile(tree, str(source), "exec"), env)
        node_cls = env["SupervisorNode"]
        calls = []
        node = SimpleNamespace(started=100.0, stale_after=2.0, startup_timeout=20.0, recovery_timeout=8.0,
                               _direct_streams={"pocket3_image_hd", "pocket3_image_low"},
                               streams={name: {"required": True, "driver": "pocket3", "stale_after_sec": 5.0}
                                        for name in ["pocket3_image_hd", "pocket3_image_low"]},
                               drivers={"pocket3": {"required": True, "startup_timeout_sec": 20}},
                               _stream_states={}, _collection_active=True, _fresh_after_ns=0,
                               _ready=False, _failed=False, _unhealthy_since={},
                               status=SimpleNamespace(set=lambda *args: calls.append(args), publish=lambda: None),
                               get_logger=lambda: SimpleNamespace(fatal=lambda *args: None))

        def diagnostic(include_low, low_age=0.01):
            values = {"phase": "receiving", "hd_published_count": 10,
                      "hd_last_publish_timestamp_ns": clock.wall_ns, "hd_latest_age_seconds": 0.01}
            if include_low:
                values.update(low_published_count=10,
                              low_last_publish_timestamp_ns=clock.wall_ns - int(low_age * 1e9),
                              low_latest_age_seconds=low_age)
            return SimpleNamespace(status=[SimpleNamespace(name="sensor_hub/pocket3", level=0, message="receiving",
                                   values=[SimpleNamespace(key=key, value=json.dumps(value)) for key, value in values.items()])])

        node_cls._on_pocket3_status(node, diagnostic(False))
        node_cls._check(node)
        self.assertFalse(node._ready)
        self.assertEqual(calls[-1][2]["missing_streams"], "pocket3_image_low")
        node_cls._on_pocket3_status(node, diagnostic(True))
        node_cls._check(node)
        self.assertTrue(node._ready)
        node_cls._on_pocket3_status(node, diagnostic(True, low_age=6.0))
        node_cls._check(node)
        self.assertEqual(calls[-1][2]["stale_streams"], "pocket3_image_low")
        self.assertEqual(calls[-1][2]["phase"], "recovery")


if __name__ == "__main__":
    unittest.main()
