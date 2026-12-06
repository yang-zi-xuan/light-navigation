"""Offline recovery checks: no ADB commands, cameras, or ROS nodes are started."""
import importlib.util
import os
import struct
import subprocess
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def camera_module():
    pytest.importorskip("cv2")
    path = Path(__file__).resolve().parents[2] / "phone_camera/examples/read_camera.py"
    spec = importlib.util.spec_from_file_location("offline_read_camera", str(path))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize("listing, serial, expected, error", [
    ("phone\tdevice\nspare\toffline", None, "phone", None),
    ("phone\tdevice\nspare\tdevice", "spare", "spare", None),
    ("phone\tdevice\nspare\tdevice", None, None, "多台.*serial.*phone.*spare"),
    ("phone\tunauthorized", None, None, "phone unauthorized.*解锁.*USB 调试"),
    ("phone\toffline", None, None, "phone offline.*重新连接"),
    ("phone\tunauthorized\nspare\toffline", None, None, "unauthorized.*offline.*解锁.*重新连接"),
    ("other\tdevice\nphone\tunauthorized", "phone", None, "phone unauthorized.*解锁"),
    ("other\tdevice", "phone", None, "未发现指定手机 phone"),
    ("emulator-5554\tdevice", None, None, "未发现实体手机"),
    ("emulator-5554\tdevice", "emulator-5554", "emulator-5554", None),
    ("", None, None, "未发现实体手机"),
    ("phone\trecovery", None, None, "phone recovery"),
])
def test_adb_device_selection(camera_module, monkeypatch, listing, serial, expected, error):
    calls = []
    def list_devices(args, **kwargs):
        calls.append(args)
        return SimpleNamespace(stdout="List of devices attached\n" + listing + "\n")
    monkeypatch.setattr(camera_module.subprocess, "run", list_devices)
    if error:
        with pytest.raises(RuntimeError, match=error):
            camera_module.ScrcpyCamera._find_device(serial)
    else:
        assert camera_module.ScrcpyCamera._find_device(serial) == expected
    assert calls == [["adb", "devices"]]


class FakeProcess:
    def __init__(self, stdout=None, hung=False):
        self.stdin, self.stdout, self.stderr = None, stdout, None
        self.returncode = None
        self.hung, self.killed, self.waits = hung, False, 0

    def poll(self):
        return self.returncode

    def send_signal(self, signal):
        if not self.hung:
            self.returncode = 0

    def wait(self, timeout):
        self.waits += 1
        if self.returncode is None:
            raise subprocess.TimeoutExpired("fake", timeout)
        return self.returncode

    def kill(self):
        self.killed = True
        self.returncode = -9


@pytest.fixture
def pipe_camera(camera_module, tmp_path):
    if os.name == "nt":
        pytest.skip("the production POSIX pipe selector requires Linux")
    reader, writer = os.pipe()
    camera = camera_module.ScrcpyCamera.__new__(camera_module.ScrcpyCamera)
    camera.width, camera.height = 1, 1
    camera.startup_timeout_sec, camera.frame_timeout_sec = 0.08, 0.08
    camera._closed, camera._stop_event = threading.Event(), None
    camera._process_lock = threading.RLock()
    camera._gst = FakeProcess()
    camera._gdp_stream = os.fdopen(reader, "rb", buffering=0)
    camera._origin_file = tmp_path / "origin"
    camera._origin_file.write_text("1000000")
    camera._clock = SimpleNamespace(start=lambda: None, map=lambda pts, seq: (pts, seq))
    camera._scrcpy = FakeProcess()
    camera._fifo, camera._tempdir = None, None
    try:
        yield camera, writer
    finally:
        camera.close()
        os.close(writer)


def test_first_frame_stall_is_bounded(pipe_camera):
    camera, _ = pipe_camera
    started = time.monotonic()
    with pytest.raises(TimeoutError, match="first"):
        next(camera.frames())
    assert time.monotonic() - started < 1.0


def test_partial_frame_does_not_extend_deadline(pipe_camera):
    camera, writer = pipe_camera
    os.write(writer, b"ab")
    with pytest.raises(TimeoutError, match="first"):
        next(camera.frames())


def gdp_packet(data, pts=0):
    header = bytearray(62)
    header[:2] = b"\x01\x00"
    struct.pack_into(">HIQ", header, 4, 1, len(data), pts)
    return header + data


def test_stall_after_a_valid_frame_is_bounded(pipe_camera):
    camera, writer = pipe_camera
    os.write(writer, gdp_packet(b"abc\x00"))
    frames = camera.frames()
    assert next(frames).shape == (1, 1, 3)
    with pytest.raises(TimeoutError, match="next"):
        next(frames)


def test_padded_bgr_rows_do_not_shift_pixels_or_the_next_frame(pipe_camera):
    camera, writer = pipe_camera
    camera.height = 2
    os.write(writer, gdp_packet(b"abcXdefY") + gdp_packet(b"ghiZjklW", 88000000))
    frames = camera.frames()
    assert next(frames).tobytes() == b"abcdef"
    assert next(frames).tobytes() == b"ghijkl"
    assert camera.last_frame_timing == (1088000000, 2)


def test_child_failure_before_fifo_writer_does_not_hang(pipe_camera):
    camera, _ = pipe_camera
    camera._scrcpy.returncode = 1
    with pytest.raises(RuntimeError, match="scrcpy exited"):
        next(camera.frames())


def test_close_interrupts_blocked_frame_read_and_reaps_children(pipe_camera):
    camera, _ = pipe_camera
    camera.startup_timeout_sec = 10.0
    process = camera._gst
    pipe = camera._gdp_stream
    process.hung = True
    outcome = []
    thread = threading.Thread(target=lambda: outcome.append(next(camera.frames(), None)))
    thread.start()
    camera.close()
    thread.join(timeout=1.0)
    assert not thread.is_alive()
    assert outcome == [None]
    assert process.killed and process.waits == 2
    assert pipe.closed
    camera.close()  # Concurrent node/finally cleanup must be harmless.


def test_failed_start_cleans_partial_processes_and_fifo(camera_module, monkeypatch):
    camera = camera_module.ScrcpyCamera.__new__(camera_module.ScrcpyCamera)
    camera._closed, camera._stop_event = threading.Event(), None
    camera._process_lock = threading.RLock()
    camera._gst = camera._scrcpy = camera._fifo = camera._tempdir = camera._gdp_stream = None
    camera.serial, camera.facing, camera.camera_id = "fake", "back", None
    camera.width, camera.height, camera.fps, camera.gst_debug = 1280, 720, 30, False
    camera.capture_width, camera.capture_height = 1280, 720
    camera.read_fps = None
    process, paths = FakeProcess(), []

    def popen(args, **kwargs):
        paths.append(camera._tempdir.name)
        if len(paths) == 1:
            return process
        raise OSError("fake decoder spawn failure")

    monkeypatch.setattr(camera_module.subprocess, "Popen", popen)
    monkeypatch.setattr(camera_module, "jetson_video_available", lambda: False)
    if os.name == "nt":
        monkeypatch.setattr(camera_module.os, "mkfifo", lambda path: path.touch(), raising=False)
    with pytest.raises(OSError, match="spawn failure"):
        camera.start()
    assert process.returncode == 0 and process.waits == 1
    assert camera._scrcpy is None and camera._gst is None
    assert not Path(paths[0]).exists()


def phone_status_node():
    pytest.importorskip("rclpy")
    from sensor_hub.phone_camera_node import PhoneCameraNode

    calls = []
    node = SimpleNamespace(
        _stop=threading.Event(), _state_lock=threading.Lock(), _camera_lock=threading.Lock(),
        _last_publish=None, _capture_started=99.0, _capture_phase="waiting", _capture_error="",
        _last_publish_timestamp_ns=None,
        _published_count=0, width=2, height=2, fps=30, startup_timeout=15.0, frame_timeout=5.0,
        capture_width=2, capture_height=2,
        reader_width=2, reader_height=2,
        read_fps=None,
        status=SimpleNamespace(set=lambda *args: calls.append(args), publish=lambda: None),
    )
    return PhoneCameraNode, node, calls


def test_phone_status_requires_first_frame_and_reports_stalls(monkeypatch):
    cls, node, calls = phone_status_node()
    from diagnostic_msgs.msg import DiagnosticStatus
    import sensor_hub.phone_camera_node as module

    monkeypatch.setattr(module.time, "monotonic", lambda: 100.0)
    cls._publish_status(node)
    assert calls[-1][1] == DiagnosticStatus.WARN
    node._capture_started = 80.0
    cls._publish_status(node)
    assert calls[-1][1] == DiagnosticStatus.ERROR
    node._last_publish = 99.0
    cls._publish_status(node)
    assert calls[-1][1] == DiagnosticStatus.OK
    node._last_publish = 90.0
    cls._publish_status(node)
    assert calls[-1][1] == DiagnosticStatus.ERROR


def test_phone_failed_capture_is_closed_before_reconnect():
    cls, node, _ = phone_status_node()
    events = []

    class Camera:
        def __init__(self, **kwargs):
            self.index = sum(event.startswith("start") for event in events) + 1

        def start(self):
            events.append("start%d" % self.index)

        def frames(self):
            if self.index == 1:
                raise TimeoutError("fake first-frame stall")
            node._stop.set()
            return iter(())

        def close(self):
            events.append("close%d" % self.index)

    node.serial, node.facing, node.camera_id = "fake", "back", None
    node.reconnect_seconds, node._camera = 0.0, None
    node._load_camera_class = lambda: Camera
    node.get_logger = lambda: SimpleNamespace(warning=lambda message: None)
    cls._capture_loop(node)
    assert events == ["start1", "close1", "start2", "close2"]
