"""Phone-only policy and resize regressions; no upstream/hardware access."""
import ast
from datetime import datetime
import os
from pathlib import Path
import shlex
import threading
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from sensor_hub.config import active_streams, buffered_streams, load_yaml, validate_config
from sensor_hub import record_cli
from sensor_hub.recording import expand_topics, required_streams, STREAM_TOPICS

ROOT = Path(__file__).resolve().parents[1]
LEGACY_STREAMS = {"phone_image", "phone_gps", "g1_imu", "g1_joint_states",
                  "depth_image", "realsense_color",
                  "realsense_imu", "odometry"}


def profile(full=False):
    return load_yaml(ROOT / "config" / ("sensors_full.yaml" if full else "sensors.yaml"))


def test_default_keeps_all_definitions_but_activates_only_phone_image_and_gps():
    config = profile()
    assert len(config["streams"]) == 8
    assert set(active_streams(config)) == {"phone_image", "phone_gps"}
    assert all(not config["drivers"][name]["enabled"] for name in ["unitree", "realsense", "odometry"])
    assert config["phone_camera"]["width"] == 640 and config["phone_camera"]["height"] == 360
    assert config["phone_camera"]["fps"] == 30
    assert config["phone_camera"]["read_fps"] == 1
    assert config["phone_gps"]["source"] == "gps"


def test_full_profile_restores_all_sources_and_original_phone_size():
    config = profile(True)
    assert set(active_streams(config)) == LEGACY_STREAMS
    assert config["phone_camera"]["width"] == 1280 and config["phone_camera"]["height"] == 720


def test_phone_image_is_required_but_satellite_fix_is_not():
    assert required_streams(profile()) == ["phone_image"]


def test_image_buffer_structure_is_retained_without_image_subscription_or_storage():
    from sensor_hub.ring_buffer import RingBuffer
    source = ROOT / "sensor_hub/buffer_manager.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if isinstance(node, ast.ImportFrom) and node.module == "__future__"
                 or isinstance(node, ast.ClassDef) and node.name == "BufferManager"]
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef))
    cls.body = [node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name in {"_setup_streams", "_get_buffer"}]
    loaded, subscriptions = [], []
    env = dict(Node=object, RingBuffer=RingBuffer, get_message=lambda name: loaded.append(name) or object,
               qos_from_config=lambda *args: None)
    exec(compile(tree, str(source), "exec"), env)
    node = SimpleNamespace(_streams=active_streams(profile()), buffers={}, _subscriptions=[],
                           _quality={}, _timestamp_sources={}, _unbuffered_streams=set(),
                           create_subscription=lambda cls, topic, cb, qos: subscriptions.append(topic),
                           get_logger=lambda: SimpleNamespace(info=lambda *a: None))
    env["BufferManager"]._setup_streams(node)
    assert set(node.buffers) == {"phone_image", "phone_gps"}
    assert set(subscriptions) == {"/sensors/phone/gps/fix"}
    assert node.buffers["phone_image"].stats().size == 0
    assert node._unbuffered_streams == {"phone_image"}
    assert loaded == ["sensor_msgs/msg/Image", "sensor_msgs/msg/NavSatFix"]
    response = SimpleNamespace(success=True, error="")
    env["BufferManager"]._get_buffer(node, SimpleNamespace(stream_name="phone_image"), response)
    assert not response.success and "/sensors/phone/image_raw" in response.error


def test_only_gps_is_buffered_by_default_and_full_profile_keeps_original_buffers():
    assert set(buffered_streams(profile())) == {"phone_gps"}
    assert set(buffered_streams(profile(True))) == LEGACY_STREAMS


def test_image_buffer_read_fails_explicitly_without_starting_a_second_camera(monkeypatch):
    pytest.importorskip("rclpy")
    from sensor_hub import stream_cli
    monkeypatch.setattr(stream_cli, "_node_names", lambda _: pytest.fail("must not start a second camera"))
    with pytest.raises(RuntimeError, match="绕过 buffer"):
        stream_cli._start_stream_nodes("phone_image", "ros2", config_path=ROOT / "config/sensors.yaml")


def test_driver_and_per_stream_switches_both_apply():
    config = profile(True)
    config["drivers"]["unitree"]["enabled"] = False
    config["streams"]["phone_gps"]["enabled"] = False
    assert not {"g1_imu", "g1_joint_states", "phone_gps"}.intersection(active_streams(config))


@pytest.mark.parametrize("section,name,value", [("drivers", "phone", "false"), ("streams", "phone_image", "false")])
def test_quoted_boolean_cannot_silently_enable_a_disabled_source(section, name, value):
    config = profile()
    config[section][name]["enabled"] = value
    with pytest.raises(ValueError, match="boolean"):
        validate_config(config)


@pytest.mark.parametrize("field,value", [("width", 0), ("height", -1), ("capture_width", True), ("fps", 2.5), ("read_fps", 0), ("read_fps", True)])
def test_bad_camera_dimensions_are_rejected(field, value):
    config = profile()
    config["phone_camera"][field] = value
    with pytest.raises(ValueError, match="positive integer"):
        validate_config(config)


def test_read_rate_must_not_exceed_source_and_can_be_disabled():
    config = profile()
    config["phone_camera"]["read_fps"] = 31
    with pytest.raises(ValueError, match="cannot exceed"):
        validate_config(config)
    config["phone_camera"]["read_fps"] = None
    validate_config(config)


@pytest.mark.parametrize("full", [False, True])
def test_launch_selects_only_enabled_adapter_groups(tmp_path, full):
    config_path = tmp_path / "sensors.yaml"
    config_path.write_text(yaml.safe_dump(profile(full)), encoding="utf-8")
    filename = ROOT / "launch/sensor_hub.launch.py"
    tree = ast.parse(filename.read_text(encoding="utf-8"))
    tree.body = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "_load_config"]
    def action(kind):
        return lambda *args, **kwargs: SimpleNamespace(kind=kind, args=args, **kwargs)
    env = dict(os=os, yaml=yaml, shlex=shlex, datetime=datetime, validate_config=validate_config, active_streams=active_streams,
               expand_topics=expand_topics, get_package_share_directory=lambda _: str(tmp_path),
               LaunchConfiguration=lambda _: SimpleNamespace(perform=lambda _: str(config_path)))
    env.update({name: action(name) for name in ["Node", "ExecuteProcess", "LogInfo", "RegisterEventHandler", "OnProcessExit", "Shutdown"]})
    exec(compile(tree, str(filename), "exec"), env)
    actions = env["_load_config"](None)
    names = {item.executable for item in actions if item.kind == "Node"}
    assert {"phone_camera_node", "phone_gps_node", "phone_navigation_node", "buffer_manager", "lifecycle_node", "supervisor_node"}.issubset(names)
    assert len(names) == (9 if full else 6)
    if not full:
        assert not {"g1_node", "realsense_node", "odometry_node"}.intersection(names)


def test_disabled_read_never_runs_discovery_or_starts_nodes(monkeypatch):
    pytest.importorskip("rclpy")
    from sensor_hub import stream_cli
    monkeypatch.setattr(stream_cli, "_node_names", lambda _: pytest.fail("must not inspect or start disabled sources"))
    monkeypatch.setattr(stream_cli.subprocess, "Popen", lambda *a, **k: pytest.fail("must not spawn"))
    with pytest.raises(RuntimeError, match="已禁用"):
        stream_cli._start_stream_nodes("g1_imu", "ros2", config_path=ROOT / "config/sensors.yaml")


@pytest.mark.parametrize("full", [False, True])
def test_record_all_follows_the_selected_profile(monkeypatch, tmp_path, full):
    calls = []
    monkeypatch.setattr(record_cli.shutil, "which", lambda _: "ros2")
    monkeypatch.setattr(record_cli, "run_recording", lambda *args, **kw: calls.append(args) or 0)
    filename = ROOT / "config" / ("sensors_full.yaml" if full else "sensors.yaml")
    assert record_cli.main(["--all", "--config", str(filename), "-o", str(tmp_path / "out")]) == 0
    topics = calls[0][2]
    assert len(calls[0][3]) == (8 if full else 2)
    if not full:
        assert set(topics) == {"/sensors/phone/image_raw", "/sensors/phone/camera_info", "/sensors/phone/status", "/sensors/phone/gps/fix", "/sensors/phone/gps/status"}


def camera_module():
    """Load actual capture implementation without the unused OpenCV UI import."""
    source = ROOT.parent / "phone_camera/examples/read_camera.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if not isinstance(node, ast.Import)
                 or all(alias.name != "cv2" for alias in node.names)]
    env = {"__file__": str(source), "__name__": "offline_camera_policy"}
    exec(compile(tree, str(source), "exec"), env)
    return SimpleNamespace(**env)


@pytest.mark.parametrize("read_fps", [None, 1])
@pytest.mark.parametrize("hardware", [False, True])
def test_decoder_pipeline_downscales_before_python_frame_reads(monkeypatch, tmp_path, read_fps, hardware):
    module = camera_module()
    # All process and ADB entrypoints are replaced: only arguments are inspected.
    monkeypatch.setitem(module.ScrcpyCamera.__init__.__globals__, "SCRCPY", tmp_path / "scrcpy")
    monkeypatch.setitem(module.ScrcpyCamera.__init__.__globals__, "SERVER", tmp_path / "server")
    monkeypatch.setitem(module.ScrcpyCamera.__init__.__globals__, "jetson_video_available", lambda: hardware)
    (tmp_path / "scrcpy").touch(); (tmp_path / "server").touch()
    monkeypatch.setattr(module.os, "access", lambda *a: True)
    monkeypatch.setattr(module.os, "mkfifo", lambda p: p.touch(), raising=False)
    commands = []
    class Process:
        stdin = stdout = stderr = None
        def poll(self): return 0
        def wait(self, timeout): return 0
    monkeypatch.setattr(module.subprocess, "Popen", lambda args, **kw: commands.append(args) or Process())
    monkeypatch.setattr(module.ScrcpyCamera, "_find_device", staticmethod(lambda serial: serial))
    camera = module.ScrcpyCamera(serial="fake", width=640, height=360, capture_width=1280, capture_height=720, read_fps=read_fps)
    try:
        camera.start()
        assert "--camera-size=1280x720" in commands[0]
        scaler = "nvvidconv" if hardware else "videoscale"
        decoder = "nvv4l2decoder" if hardware else "avdec_h264"
        assert decoder in commands[1]
        if hardware:
            assert "compute-hw=2" in commands[1]
            assert "video/x-raw,format=BGRx,width=640,height=360" in commands[1]
        assert "video/x-raw,format=BGR,width=640,height=360" in commands[1]
        assert commands[1].index(scaler) < commands[1].index("fdsink")
        assert "fd=1" not in commands[1]
        assert "leaky=downstream" in commands[1] and "max-size-buffers=1" in commands[1]
        assert "max-size-bytes=0" in commands[1] and "max-size-time=0" in commands[1]
        assert "sync=false" in commands[1]
        if read_fps:
            memory = "video/x-raw(memory:NVMM)" if hardware else "video/x-raw"
            assert f"caps={memory},framerate=30/1" in commands[1]
            assert commands[1].index("capssetter") < commands[1].index("videorate")
            assert "drop-only=true" in commands[1]
            assert f"{memory},framerate=1/1" in commands[1]
            assert commands[1].index(decoder) < commands[1].index("videorate") < commands[1].index(scaler)
        else:
            assert "videorate" not in commands[1]
            assert "capssetter" not in commands[1]
        assert camera.width * camera.height * 3 == 691200
    finally:
        camera.close()


def test_odd_size_keeps_software_color_path():
    module = camera_module()
    for width, height in ((641, 360), (640, 361)):
        cmd = module.decoder_command("fixture.mkv", width, height, 30, 10, 4, hardware=True)
        assert "avdec_h264" in cmd and "nvvidconv" not in cmd
        assert f"video/x-raw,format=BGR,width={width},height={height}" in cmd


def test_published_image_and_camera_info_match_reduced_frame_size():
    pytest.importorskip("rclpy")
    from sensor_hub.phone_camera_node import PhoneCameraNode
    from builtin_interfaces.msg import Time
    images, infos = [], []
    node = SimpleNamespace(width=640, height=360, frame_id="phone", image_pub=SimpleNamespace(publish=images.append),
                           info_pub=SimpleNamespace(publish=infos.append), _state_lock=threading.Lock(),
                           _published_count=0, get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1, nanosec=2))))
    PhoneCameraNode._publish_frame(node, np.zeros((360, 640, 3), dtype=np.uint8))
    assert (images[0].width, images[0].height, images[0].step, len(images[0].data)) == (640, 360, 1920, 691200)
    assert (infos[0].width, infos[0].height) == (640, 360)
