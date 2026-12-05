"""Storage regressions with real temporary SQLite files; no ROS/hardware."""
import json
import ast
from datetime import datetime
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
from types import SimpleNamespace

import pytest
import yaml

from sensor_hub import recording, record_cli


GPS = recording.STREAM_TOPICS["phone_gps"][0]
IMU = recording.STREAM_TOPICS["g1_imu"][0]


def bag(output, partitions, declared_count=None):
    output.mkdir(parents=True, exist_ok=True)
    total, files = 0, []
    for index, counts in enumerate(partitions):
        name = "capture_%d.db3" % index
        files.append(name)
        connection = sqlite3.connect(str(output / name))
        connection.executescript(
            "CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT);"
            "CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB);"
        )
        for topic_id, (topic, count) in enumerate(counts.items(), 1):
            connection.execute("INSERT INTO topics VALUES(?,?,?,?)", (topic_id, topic, "test/msg/Synthetic", "cdr"))
            for stamp in range(count):
                connection.execute("INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)", (topic_id, stamp, b"synthetic"))
            total += count
        connection.commit()
        connection.close()
    (output / "metadata.yaml").write_text(yaml.safe_dump({"rosbag2_bagfile_information": {
        "storage_identifier": "sqlite3", "relative_file_paths": files,
        "message_count": total if declared_count is None else declared_count,
    }}), encoding="utf-8")


def test_selection_includes_calibration_and_deduplicates_shared_status():
    selected, topics = recording.select_topics(["g1_imu", "g1_joint_states", "depth_image", "g1_imu"])
    assert selected == ["g1_imu", "g1_joint_states", "depth_image"]
    assert topics.count("/sensors/g1/status") == 1
    assert "/sensors/depth/camera_info" in topics
    assert "/sensors/realsense/status" in topics  # Carries depth_scale_m.


@pytest.mark.parametrize("selected", [[], ["unknown"], ["phone_gps", "bad"]])
def test_unknown_selection_is_rejected(selected):
    with pytest.raises(ValueError):
        recording.select_topics(selected)


def test_all_uses_only_known_project_topics_and_includes_auxiliaries():
    selected, topics = recording.select_topics(recording.STREAM_TOPICS)
    assert len(selected) == 16
    assert "/sensors/phone/camera_info" in topics
    assert "/sensors/phone/gps/status" in topics
    assert all(topic.startswith("/sensors/") for topic in topics)


@pytest.mark.parametrize("topics", [[], ["relative"], ["/bad topic"]])
def test_bad_topic_whitelist_rejected(topics):
    with pytest.raises(ValueError):
        recording.expand_topics(topics)


def test_required_streams_respects_disabled_and_optional_drivers():
    config = {"streams": {
        "g1_imu": {"required": True, "driver": "g1"},
        "depth_image": {"required": True, "driver": "realsense"},
        "phone_image": {"required": True, "driver": "phone"},
        "phone_gps": {"required": False},
    }, "drivers": {"realsense": {"enabled": False}, "phone": {"required": False}}}
    assert recording.required_streams(config) == ["g1_imu"]


def test_split_databases_are_all_counted_and_closed(tmp_path):
    output = tmp_path / "bag"
    bag(output, [{GPS: 3, IMU: 5}, {GPS: 2, IMU: 7}])
    result = recording.inspect_bag(output, [GPS, IMU], [GPS, IMU])
    assert result["ok"]
    assert result["topic_counts"] == {GPS: 5, IMU: 12}
    assert len(result["files"]) == 2
    assert result["message_count"] == 17


@pytest.mark.parametrize("counts", [{GPS: 0}, {"/sensors/phone/gps/status": 5}])
def test_empty_or_status_only_bag_is_not_success(tmp_path, counts):
    bag(tmp_path, [counts])
    result = recording.inspect_bag(tmp_path, [GPS], [GPS])
    assert not result["ok"]
    assert result["missing_required_topics"] == [GPS]


def test_all_reports_optional_gaps_without_claiming_completeness(tmp_path):
    bag(tmp_path, [{IMU: 2}])
    result = recording.inspect_bag(tmp_path, [IMU, GPS], [IMU])
    assert result["ok"] and result["warnings"]
    assert result["missing_topics"] == [GPS]


def test_metadata_count_mismatch_fails(tmp_path):
    bag(tmp_path, [{GPS: 2}], declared_count=99)
    assert not recording.inspect_bag(tmp_path, [GPS], [GPS])["ok"]


@pytest.mark.parametrize("fault", ["missing", "corrupt", "wal", "outside", "duplicate"])
def test_unfinalized_or_invalid_file_set_fails(tmp_path, fault):
    bag(tmp_path, [{GPS: 2}])
    path = tmp_path / "capture_0.db3"
    if fault == "missing":
        path.unlink()
    elif fault == "corrupt":
        path.write_bytes(b"not SQLite")
    elif fault == "wal":
        Path(str(path) + "-wal").write_bytes(b"pending")
    else:
        metadata = yaml.safe_load((tmp_path / "metadata.yaml").read_text(encoding="utf-8"))
        metadata["rosbag2_bagfile_information"]["relative_file_paths"] = (
            ["../outside.db3"] if fault == "outside" else ["capture_0.db3"] * 2)
        (tmp_path / "metadata.yaml").write_text(yaml.safe_dump(metadata), encoding="utf-8")
    assert not recording.inspect_bag(tmp_path, [GPS], [GPS])["ok"]


@pytest.fixture
def controller(monkeypatch, tmp_path):
    state = SimpleNamespace(now=0.0, running=True, wait_interrupt=False, signals=[], waits=[], returncode=2,
                            counts={GPS: 3, "/sensors/phone/gps/status": 2})
    output = tmp_path / "recording"
    process = SimpleNamespace(pid=12345, returncode=None)
    process.poll = lambda: None if state.running else process.returncode

    def wait(timeout):
        state.waits.append(timeout)
        if state.wait_interrupt:
            state.wait_interrupt = False
            raise KeyboardInterrupt
        if not state.running:
            return process.returncode
        state.now += timeout
        raise subprocess.TimeoutExpired("fake-rosbag", timeout)

    process.wait = wait

    def send(proc, signum):
        assert proc is process
        state.signals.append(signum)
        state.running = False
        process.returncode = state.returncode

    def start(command, **options):
        state.command = command
        bag(output, [state.counts])
        return process

    monkeypatch.setattr(recording, "time", SimpleNamespace(monotonic=lambda: state.now))
    monkeypatch.setattr(recording.subprocess, "Popen", start)
    monkeypatch.setattr(recording, "_send_signal", send)
    monkeypatch.setattr(recording.shutil, "disk_usage", lambda _: SimpleNamespace(free=10**12))
    return state, output


def test_duration_stop_accepts_foxy_sigint_exit_only_with_verified_data(controller):
    state, output = controller
    assert recording.run_recording("ros2", output, [GPS], [GPS], [GPS], seconds=1) == 0
    report = json.loads((output / "recording_report.json").read_text(encoding="utf-8"))
    assert state.signals == [signal.SIGINT]
    assert report["returncode"] == 2 and report["status"] == "completed"
    assert report["validation"]["message_count"] == 5


def test_ctrl_c_stops_only_the_owned_recorder(controller):
    state, output = controller
    state.wait_interrupt = True
    assert recording.run_recording("ros2", output, [GPS], [GPS], [GPS]) == 0
    assert state.signals == [signal.SIGINT]
    assert "node" not in state.command and "run" not in state.command


def test_disk_low_during_recording_flushes_but_reports_early_failure(monkeypatch, controller):
    state, output = controller
    space = iter([10**12, 0])
    monkeypatch.setattr(recording.shutil, "disk_usage", lambda _: SimpleNamespace(free=next(space)))
    assert recording.run_recording("ros2", output, [GPS], [GPS], [GPS]) == 2
    assert state.signals == [signal.SIGINT]
    report = json.loads((output / "recording_report.json").read_text(encoding="utf-8"))
    assert report["stop_reason"] == "disk_low" and report["validation"]["message_count"] == 5


def test_crash_during_intentional_stop_is_not_masked(controller):
    state, output = controller
    state.returncode = -11
    assert recording.run_recording("ros2", output, [GPS], [GPS], [GPS], seconds=1) == 2


@pytest.mark.parametrize("mode", ["existing", "disk_low", "bad_qos"])
def test_failed_preflight_never_spawns_a_process(monkeypatch, tmp_path, mode):
    output = tmp_path / "recording"
    if mode == "existing":
        output.mkdir()
    monkeypatch.setattr(recording.shutil, "disk_usage", lambda _: SimpleNamespace(free=0 if mode == "disk_low" else 10**12))
    monkeypatch.setattr(recording.subprocess, "Popen", lambda *a, **k: pytest.fail("must not spawn"))
    with pytest.raises(ValueError):
        recording.run_recording("ros2", output, [GPS], [GPS], [GPS],
                                qos_path=tmp_path / "absent" if mode == "bad_qos" else None)


@pytest.mark.parametrize("field,value", [("seconds", float("nan")), ("seconds", -1),
                                         ("min_free_mb", float("inf")), ("stop_timeout", 0)])
def test_invalid_limits_are_rejected(tmp_path, field, value):
    with pytest.raises(ValueError):
        recording.run_recording("ros2", tmp_path / "bag", [GPS], [GPS], [GPS], **{field: value})


def test_graceful_timeout_escalation_is_bounded(monkeypatch):
    waits, signals = [], []

    def wait(timeout):
        waits.append(timeout)
        if len(waits) < 3:
            raise subprocess.TimeoutExpired("stuck-recorder", timeout)

    monkeypatch.setattr(recording, "_send_signal", lambda p, s: signals.append(s))
    process = SimpleNamespace(poll=lambda: None, wait=wait)
    assert not recording.stop_recorder(process, 0.1)
    assert waits == [0.1, 5.0, 2.0]
    assert signals[:2] == [signal.SIGINT, signal.SIGTERM]


def test_finalization_restores_parent_signal_handlers_after_errors():
    original = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
    with pytest.raises(RuntimeError):
        with recording._finalizing():
            assert signal.getsignal(signal.SIGINT) == signal.SIG_IGN
            raise RuntimeError("flush error")
    assert {s: signal.getsignal(s) for s in original} == original


def test_default_output_is_checkout_local_and_honors_data_override(monkeypatch, tmp_path):
    monkeypatch.delenv("SENSOR_HUB_DATA_DIR", raising=False)
    assert recording.default_output("multi").parent == Path(recording.__file__).resolve().parents[2] / "data"
    monkeypatch.setenv("SENSOR_HUB_DATA_DIR", str(tmp_path))
    assert recording.default_output("multi").parent == tmp_path


@pytest.mark.parametrize("selection", [["--streams", "phone_gps"],
                                        ["--streams", "phone_gps,g1_imu"], ["--all"]])
def test_cli_single_multi_all_are_passive(monkeypatch, tmp_path, selection):
    captured = {}
    monkeypatch.setattr(record_cli.shutil, "which", lambda _: "ros2")

    def capture(*args, **kwargs):
        captured["args"] = args
        return 0

    monkeypatch.setattr(record_cli, "run_recording", capture)
    assert record_cli.main(selection + ["-o", str(tmp_path / "out")]) == 0
    args = captured["args"]
    assert GPS in args[2]
    if "--all" in selection:
        assert args[3] == ["/sensors/phone/image_raw", GPS]
        assert "/sensors/phone/camera_info" in args[2]
        assert "/sensors/depth/image_raw" not in args[2]
    else:
        assert args[3] == args[4]


def test_alias_uses_same_passive_entry(monkeypatch):
    captured = []
    monkeypatch.setattr(record_cli, "main", lambda args: captured.append(args) or 0)
    assert record_cli.record_depth_image(["--seconds", "3"]) == 0
    assert captured == [["--streams", "depth_image", "--seconds", "3"]]


def test_real_child_process_writes_and_verifies_temporary_sqlite(monkeypatch, tmp_path):
    """Exercise the OS process/file boundary with synthetic messages, not ROS."""
    output = tmp_path / "result"
    worker = tmp_path / "synthetic_recorder.py"
    worker.write_text('''import json, pathlib, sqlite3, sys
p=pathlib.Path(sys.argv[1]); p.mkdir()
c=sqlite3.connect(str(p/'capture_0.db3'))
c.executescript("CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT,serialization_format TEXT); CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB);")
for i,topic in enumerate(sys.argv[2:],1):
 c.execute("INSERT INTO topics VALUES(?,?,?,?)",(i,topic,'test/msg/Synthetic','cdr'))
 c.execute("INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)",(i,i,b'synthetic'))
c.commit(); c.close()
(p/'metadata.yaml').write_text(json.dumps({'rosbag2_bagfile_information':{'storage_identifier':'sqlite3','relative_file_paths':['capture_0.db3'],'message_count':len(sys.argv)-2}}))
''', encoding="utf-8")
    real_popen = subprocess.Popen

    def start(command, **options):
        return real_popen([sys.executable, str(worker), str(output), *recording.expand_topics([GPS, IMU])], **options)

    monkeypatch.setattr(recording.subprocess, "Popen", start)
    assert recording.run_recording("synthetic-ros2", output, [GPS, IMU], [GPS, IMU], [GPS, IMU], min_free_mb=0) == 0
    report = json.loads((output / "recording_report.json").read_text(encoding="utf-8"))
    assert report["validation"]["topic_counts"] == dict.fromkeys(recording.expand_topics([GPS, IMU]), 1)
    assert report["status"] == "completed" and report["stop_reason"] == "process_exit"


def test_missing_calibration_is_reported_as_a_gap(monkeypatch, controller):
    state, output = controller
    image_topic = recording.STREAM_TOPICS["depth_image"][0]
    state.counts = {image_topic: 2}
    assert recording.run_recording("ros2", output, [image_topic], [image_topic], [], seconds=1) == 0
    report = json.loads((output / "recording_report.json").read_text(encoding="utf-8"))
    assert report["status"] == "completed_with_gaps"
    assert "/sensors/depth/camera_info" in report["validation"]["missing_auxiliary_topics"]


def test_status_only_bag_fails_even_when_all_selected_streams_are_optional(tmp_path):
    bag(tmp_path, [{"/sensors/phone/gps/status": 3}])
    assert not recording.inspect_bag(tmp_path, [GPS], [])["ok"]


def test_enabled_launch_uses_passive_wrapper_with_original_whitelist(tmp_path):
    """Build launch actions with data carriers, without importing ROS launch."""
    from sensor_hub.config import active_streams, validate_config
    config_path = tmp_path / "sensors.yaml"
    config_path.write_text(yaml.safe_dump({"recording": {
        "enabled": True, "output_dir": str(tmp_path / "data"), "topics": [GPS],
    }}), encoding="utf-8")
    source = Path(recording.__file__).resolve().parents[1] / "launch/sensor_hub.launch.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "_load_config"]

    def action(kind):
        return lambda *args, **kwargs: SimpleNamespace(kind=kind, args=args, **kwargs)

    env = {"yaml": yaml, "os": os, "datetime": datetime,
           "validate_config": validate_config, "active_streams": active_streams, "expand_topics": recording.expand_topics,
           "get_package_share_directory": lambda _: str(tmp_path),
           "LaunchConfiguration": lambda _: SimpleNamespace(perform=lambda _: str(config_path))}
    env.update({name: action(name) for name in ["Node", "ExecuteProcess", "LogInfo", "RegisterEventHandler", "OnProcessExit", "Shutdown"]})
    exec(compile(tree, str(source), "exec"), env)
    actions = env["_load_config"](None)
    recorder = next(item for item in actions if item.kind == "ExecuteProcess")
    assert recorder.cmd[:4] == ["ros2", "run", "sensor_hub", "record_data"]
    assert recorder.cmd[4:6] == ["--topics", GPS]
    assert "--min-free-mb" in recorder.cmd


@pytest.mark.parametrize("settings", [{"split_size_mb": 0}, {"min_free_mb": float("nan")},
                                       {"enabled": True, "topics": []}, ["wrong-root"]])
def test_bad_recording_config_is_rejected(settings):
    from sensor_hub.config import active_streams, validate_config
    with pytest.raises(ValueError):
        validate_config({"recording": settings})
