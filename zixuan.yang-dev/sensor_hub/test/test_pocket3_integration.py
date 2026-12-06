"""Pocket 3 integration policy and health regressions, without live devices.

ROS-dependent methods are exercised with the same small adapters used by the
existing offline policy tests. No camera, ROS discovery or child is started.
"""
import ast
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shlex
from types import SimpleNamespace

import pytest
import yaml

from sensor_hub.config import active_streams, buffered_streams, load_yaml, validate_config
from sensor_hub import record_cli
from sensor_hub.messages import SampleMeta
from sensor_hub.recording import expand_topics, required_streams, select_topics
from sensor_hub.ring_buffer import RingBuffer
from sensor_hub.timestamp import message_sensor_timestamp, message_type_name


ROOT = Path(__file__).resolve().parents[1]
PROFILE = ROOT / "config/sensors_pocket3.yaml"


def _load_methods(filename, class_name, methods, env):
    """Execute actual node methods with fake ROS boundaries, never a live node."""
    tree = ast.parse(filename.read_text(encoding="utf-8"))
    cls = next(item for item in tree.body if isinstance(item, ast.ClassDef) and item.name == class_name)
    cls.bases = [ast.Name(id="object", ctx=ast.Load())]
    cls.body = [item for item in cls.body if isinstance(item, ast.FunctionDef) and item.name in methods]
    tree.body = [item for item in tree.body if isinstance(item, ast.ImportFrom) and item.module == "__future__"] + [cls]
    ast.fix_missing_locations(tree)
    exec(compile(tree, str(filename), "exec"), env)
    return env[class_name]


def test_pocket_only_profile_preserves_default_phone_and_optional_pocket_policy():
    default = load_yaml(ROOT / "config/sensors_codex.yaml")
    assert set(active_streams(default)) == {"phone_image", "phone_image_hd", "phone_gps",
                                            "pocket3_image_hd", "pocket3_image_low", "pocket3_state"}
    assert default["drivers"]["pocket3"]["enabled"]
    assert not default["drivers"]["pocket3"]["required"]
    assert not default["streams"]["pocket3_image"]["enabled"]
    assert set(buffered_streams(default)) == {"phone_gps", "pocket3_state"}
    assert set(required_streams(default)) == {"phone_image", "phone_image_hd"}
    pocket = load_yaml(PROFILE)
    assert set(active_streams(pocket)) == {"pocket3_image", "pocket3_image_hd", "pocket3_image_low", "pocket3_state"}
    assert set(buffered_streams(pocket)) == {"pocket3_state"}
    assert set(required_streams(pocket)) == {"pocket3_image", "pocket3_image_hd", "pocket3_image_low", "pocket3_state"}
    assert pocket["pocket3"]["capture_fps"] == pocket["pocket3"]["publish_fps"] == 30
    assert pocket["pocket3"]["status_poll_hz"] == 10
    assert (pocket["pocket3"]["capture_width"], pocket["pocket3"]["capture_height"]) == (1280, 720)


@pytest.mark.parametrize("field,value", [
    ("publish_fps", 31), ("publish_fps", 0), ("status_poll_hz", float("nan")),
    ("capture_fps", True), ("width", 1920), ("capture_height", 0), ("fourcc", "H264"),
])
def test_invalid_pocket_capture_policy_is_rejected_before_hardware_open(field, value):
    config = load_yaml(PROFILE)
    config["pocket3"][field] = value
    with pytest.raises(ValueError):
        validate_config(config)


def _launch_actions(config, tmp_path):
    filename = ROOT / "launch/sensor_hub.launch.py"
    path = tmp_path / "sensors.yaml"
    path.write_text(yaml.safe_dump(config), encoding="utf-8")
    tree = ast.parse(filename.read_text(encoding="utf-8"))
    tree.body = [item for item in tree.body if isinstance(item, ast.FunctionDef) and item.name == "_load_config"]

    def action(kind):
        return lambda *args, **kwargs: SimpleNamespace(kind=kind, args=args, **kwargs)

    env = dict(os=os, yaml=yaml, shlex=shlex, datetime=datetime, validate_config=validate_config,
               active_streams=active_streams, expand_topics=expand_topics,
               get_package_share_directory=lambda _: str(tmp_path),
               LaunchConfiguration=lambda _: SimpleNamespace(perform=lambda _: str(path)))
    env.update({name: action(name) for name in
                ["Node", "ExecuteProcess", "LogInfo", "RegisterEventHandler", "OnProcessExit", "Shutdown"]})
    exec(compile(tree, str(filename), "exec"), env)
    return env["_load_config"](None)


@pytest.mark.parametrize("profile,pocket", [("sensors_codex.yaml", "pocket3"), ("sensors_phone_pocket4.yaml", "pocket4")])
def test_pocket_launch_enrolls_video_and_preserves_scheduler_path(monkeypatch, tmp_path, profile, pocket):
    scheduler = "/home/unitree/Astra Navigation/operations/cpu_scheduler/scheduler.py"
    monkeypatch.setenv("ASTRA_CPU_SCHEDULER", scheduler)
    nodes = {action.name: action for action in _launch_actions(load_yaml(ROOT / "config" / profile), tmp_path)
             if action.kind == "Node"}
    assert shlex.split(nodes[pocket + "_node"].prefix) == ["/usr/bin/python3", scheduler, "run", "realtime-video", "--"]
    assert nodes["phone_camera_node"].prefix is None


@pytest.mark.parametrize("enabled", [(True, True), (True, False), (False, True)])
def test_unified_launch_opens_one_pocket_node_for_either_or_both_streams(tmp_path, enabled):
    config = load_yaml(PROFILE)
    for name, value in zip(["pocket3_image", "pocket3_state"], enabled):
        config["streams"][name]["enabled"] = value
    actions = _launch_actions(config, tmp_path)
    nodes = [item.executable for item in actions if item.kind == "Node"]
    assert nodes.count("pocket3_node") == 1
    assert set(nodes) == {"pocket3_node", "buffer_manager", "lifecycle_node", "supervisor_node"}
    assert not [item for item in actions if item.kind == "ExecuteProcess"]


def test_disabling_pocket_driver_prevents_adapter_start_even_with_enabled_streams(tmp_path):
    config = load_yaml(PROFILE)
    config["drivers"]["pocket3"]["enabled"] = False
    assert not active_streams(config)
    nodes = [item.executable for item in _launch_actions(config, tmp_path) if item.kind == "Node"]
    assert "pocket3_node" not in nodes


def test_image_recording_includes_readback_and_calibration_without_duplicate_topics():
    selected, topics = select_topics(["pocket3_image", "pocket3_state", "pocket3_image"])
    assert selected == ["pocket3_image", "pocket3_state"]
    assert set(topics) == {"/sensors/pocket3/image_raw", "/sensors/pocket3/camera_info",
                           "/sensors/pocket3/state", "/sensors/pocket3/status"}
    assert len(topics) == 4
    assert set(expand_topics(["/sensors/pocket3/image_raw"])) == set(topics)
    _, state_topics = select_topics(["pocket3_state"])
    assert set(state_topics) == {"/sensors/pocket3/state", "/sensors/pocket3/status"}


def test_record_all_with_pocket_profile_remains_passive_and_requires_both_streams(monkeypatch, tmp_path):
    calls = []
    monkeypatch.setattr(record_cli.shutil, "which", lambda _: "ros2")
    monkeypatch.setattr(record_cli, "run_recording", lambda *args, **kwargs: calls.append((args, kwargs)) or 0)
    assert record_cli.main(["--all", "--config", str(PROFILE), "-o", str(tmp_path / "bag")]) == 0
    args, kwargs = calls[0]
    assert set(args[3]) == set(args[4]) == {"/sensors/pocket3/image_raw", "/sensors/pocket3/image_hd_raw", "/sensors/pocket3/image_low_raw", "/sensors/pocket3/state"}
    assert set(args[2]) == {"/sensors/pocket3/image_raw", "/sensors/pocket3/state",
                            "/sensors/pocket3/camera_info", "/sensors/pocket3/status",
                            "/sensors/pocket3/image_hd_raw", "/sensors/pocket3/camera_info_hd",
                            "/sensors/pocket3/image_low_raw", "/sensors/pocket3/camera_info_low"}


def test_buffer_manager_subscribes_only_to_small_state_not_high_rate_image():
    subscriptions, loaded = [], []
    cls = _load_methods(ROOT / "sensor_hub/buffer_manager.py", "BufferManager", {"_setup_streams"},
                        dict(RingBuffer=RingBuffer,
                             get_message=lambda name: loaded.append(name) or object,
                             qos_from_config=lambda *args: None))
    node = SimpleNamespace(_streams=active_streams(load_yaml(PROFILE)), buffers={}, _subscriptions=[],
                           _quality={}, _timestamp_sources={}, _unbuffered_streams=set(),
                           create_subscription=lambda msg, topic, cb, qos: subscriptions.append(topic),
                           get_logger=lambda: SimpleNamespace(info=lambda *args: None))
    cls._setup_streams(node)
    assert subscriptions == ["/sensors/pocket3/state"]
    assert node._unbuffered_streams == {"pocket3_image", "pocket3_image_hd", "pocket3_image_low"}
    assert node.buffers["pocket3_image"].stats().size == 0
    assert set(loaded) == {"sensor_msgs/msg/Image", "sensor_hub_msgs/msg/Pocket3State"}


def _state_buffer():
    clock = SimpleNamespace(wall_ns=1_800_000_000_000_000_000)
    env = dict(math=math, SampleMeta=SampleMeta, now_ns=lambda: clock.wall_ns,
               message_sensor_timestamp=message_sensor_timestamp, message_type_name=message_type_name,
               NavSatFix=type("FakeNavSatFix", (), {}),
               NavSatStatus=SimpleNamespace(STATUS_FIX=0, SERVICE_GPS=1))
    cls = _load_methods(ROOT / "sensor_hub/buffer_manager.py", "BufferManager", {"_callback"}, env)
    node = SimpleNamespace(_collection_active=True, _timestamp_sources={"pocket3_state": "header"},
                           _quality={"pocket3_state": {"timestamp_zero_count": 0, "timestamp_regression_count": 0}},
                           _last_sensor_ns={}, _errors={}, _no_fix_streams=set(),
                           buffers={"pocket3_state": RingBuffer("pocket3_state", capacity=4, sample_hz=0)})
    return cls, node, clock


def _state(valid, seconds):
    return SimpleNamespace(valid=valid, header=SimpleNamespace(stamp=SimpleNamespace(sec=seconds, nanosec=0)))


def test_invalid_pocket_feedback_is_not_promoted_to_a_valid_buffer_sample():
    cls, node, clock = _state_buffer()
    cls._callback(node, _state(False, 9999), "pocket3_state", "/sensors/pocket3/state")
    latest = node.buffers["pocket3_state"].latest()
    assert latest.valid is False
    assert "pocket3_state" not in node._last_sensor_ns
    assert "unavailable" in node._errors["pocket3_state"]
    clock.wall_ns += 1_000_000_000
    cls._callback(node, _state(True, 100), "pocket3_state", "/sensors/pocket3/state")
    assert node.buffers["pocket3_state"].latest().valid is True
    assert node._last_sensor_ns["pocket3_state"] == 100_000_000_000
    assert not node._errors


def _supervisor():
    clock = SimpleNamespace(now=100.0, wall_ns=1_800_000_000_000_000_000)
    env = dict(json=json, math=math,
               time=SimpleNamespace(monotonic=lambda: clock.now, time_ns=lambda: clock.wall_ns),
               DiagnosticStatus=SimpleNamespace(OK=0, WARN=1, ERROR=2))
    cls = _load_methods(ROOT / "sensor_hub/supervisor_node.py", "SupervisorNode",
                        {"_on_pocket3_status", "_on_phone_status", "_on_camera_status", "_callback", "_check"}, env)
    calls = []
    node = SimpleNamespace(started=clock.now, stale_after=2.0, startup_timeout=20.0, recovery_timeout=8.0,
                           streams={"pocket3_image": {"required": True, "driver": "pocket3"}},
                           drivers={"pocket3": {"required": True, "startup_timeout_sec": 20}},
                           _direct_streams={"pocket3_image"}, _stream_states={},
                           _collection_active=True, _fresh_after_ns=0, _ready=False, _failed=False,
                           _unhealthy_since={}, status=SimpleNamespace(set=lambda *args: calls.append(args), publish=lambda: None),
                           get_logger=lambda: SimpleNamespace(fatal=lambda *args: None))
    return cls, node, clock, calls


def _camera_diagnostic(clock, name="sensor_hub/pocket3", phase="receiving"):
    values = {"published_count": 5, "last_publish_timestamp_ns": clock.wall_ns,
              "latest_age_seconds": 0.01, "phase": phase}
    return SimpleNamespace(status=[SimpleNamespace(name=name, level=0, message="receiving",
        values=[SimpleNamespace(key=key, value=json.dumps(value)) for key, value in values.items()])])


def test_pocket_health_uses_its_own_diagnostic_and_times_out_after_silence():
    cls, node, clock, calls = _supervisor()
    cls._on_pocket3_status(node, _camera_diagnostic(clock, name="sensor_hub/phone_camera"))
    assert not node._stream_states
    cls._on_pocket3_status(node, _camera_diagnostic(clock))
    cls._check(node)
    assert node._ready and calls[-1][2]["phase"] == "running"
    clock.now += 2.1
    clock.wall_ns += 2_100_000_000
    cls._check(node)
    assert calls[-1][2]["stale_streams"] == "pocket3_image"
    assert calls[-1][2]["phase"] == "recovery"
    clock.now += 8.1
    with pytest.raises(SystemExit):
        cls._check(node)


def test_empty_direct_image_buffer_does_not_override_healthy_device_diagnostic():
    cls, node, clock, calls = _supervisor()
    cls._on_pocket3_status(node, _camera_diagnostic(clock))
    cls._callback(node, SimpleNamespace(status=[SimpleNamespace(name="sensor_hub/buffer/pocket3_image",
        level=1, message="buffer intentionally disabled", values=[])]))
    cls._check(node)
    assert node._ready and calls[-1][2]["invalid_streams"] == ""


def test_reconnecting_camera_cannot_be_healthy_from_an_old_publish_count():
    cls, node, clock, calls = _supervisor()
    cls._on_pocket3_status(node, _camera_diagnostic(clock, phase="reconnecting"))
    cls._check(node)
    assert not node._ready
    assert calls[-1][2]["invalid_streams"] == "pocket3_image"
