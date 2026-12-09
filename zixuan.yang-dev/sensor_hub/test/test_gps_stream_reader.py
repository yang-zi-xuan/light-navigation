"""Unified navigation GPS stream lifecycle without Android or a ROS graph."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest


ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("gps_stream_reader", ROOT / "phone_gps/read_gps.py")
reader = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reader)


def response(stdout="", returncode=0, stderr=""):
    return SimpleNamespace(stdout=stdout, returncode=returncode, stderr=stderr)


def test_gps_reader_uses_same_app_as_walking_route(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    path = tmp_path / "astra" / "lightnav-phone-app"
    path.parent.mkdir()
    path.write_text(reader.navigation_app.LIGHTNAV, encoding="ascii")
    selected = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(selected)
    assert selected.HELPER_ACTIVITY == reader.navigation_app.activity(reader.navigation_app.LIGHTNAV)
    assert selected.HELPER_APK.parent.name == reader.navigation_app.LIGHTNAV


def test_start_binds_navigation_stream_without_install_or_target_change(monkeypatch):
    calls = []
    monkeypatch.setattr(reader, "prepare_helper", lambda *_: pytest.fail("implicit APK deployment"))
    monkeypatch.setattr(reader, "adb_result", lambda *args: calls.append(args) or response())
    request_id = reader.start_location_stream("phone", provider_mode="gps")
    assert len(calls) == 1
    args = calls[0]
    assert reader.HELPER_ACTIVITY in args
    assert "gps_stream" in args and request_id in args
    assert ".LocationActivity" not in " ".join(args)
    assert not any("destination" in arg or "waypoint" in arg or "viewport" in arg for arg in args)


def test_android_launch_error_is_not_success(monkeypatch):
    monkeypatch.setattr(reader, "adb_result", lambda *_: response("Error: Activity class does not exist."))
    with pytest.raises(RuntimeError):
        reader.start_location_stream("phone", provider_mode="gps")


@pytest.mark.parametrize("mode", ["gps", "network", "auto"])
def test_provider_request_is_preserved_for_unified_page(monkeypatch, mode):
    calls = []
    monkeypatch.setattr(reader, "adb_result", lambda *args: calls.append(args) or response())
    reader.start_location_stream("phone", provider_mode=mode)
    args = calls[0]
    assert args[args.index("provider_mode") + 1] == mode


def test_no_fix_heartbeat_uses_phone_elapsed_clock_and_stays_no_fix(monkeypatch):
    raw = {"status": "no_fix", "request_id": "request-1", "provider_mode": "gps",
           "stream_active": True, "updated_elapsed_realtime_ms": 100000,
           "updated_at_unix_ms": 1}
    calls = []
    def adb(*args):
        calls.append(args)
        return response("100.5 50.0") if args[-1] == "/proc/uptime" else response(json.dumps(raw))
    monkeypatch.setattr(reader, "adb_result", adb)
    monkeypatch.setattr(reader, "time", SimpleNamespace(
        monotonic=lambda: 12345.0, strftime=reader.time.strftime, time=reader.time.time))
    result = reader.read_location_stream_result("phone", "request-1", provider_mode="gps")
    assert result["snapshot_age_seconds"] == 0.5
    assert result["status"] == "no_fix" and result["location"] is None
    assert result["stream_active"] is True
    assert len(calls) == 2
    assert all("start" not in call and "install" not in call for call in calls)


@pytest.mark.parametrize("stamp,clock", [(True, "100.5"), (float("nan"), "100.5"),
                                        (105000, "100.5"), (100000, "invalid")])
def test_invalid_stream_clock_cannot_claim_freshness(monkeypatch, stamp, clock):
    raw = {"status": "no_fix", "request_id": "request-1", "stream_active": True,
           "updated_elapsed_realtime_ms": stamp}
    monkeypatch.setattr(reader, "adb_result", lambda *args: response(
        clock if args[-1] == "/proc/uptime" else json.dumps(raw)))
    result = reader.read_location_stream_result("phone", "request-1")
    assert result["snapshot_age_seconds"] is None
    assert result["stream_observation_error"]


def test_stream_heartbeat_does_not_change_gps_acquisition_time(monkeypatch):
    raw = {"status": "ok", "request_id": "request-1", "stream_active": True,
           "updated_elapsed_realtime_ms": 100000, "provider": "gps",
           "latitude": 31.0, "longitude": 117.0, "time_unix_ms": 1,
           "elapsed_realtime_nanos": 1000}
    monkeypatch.setattr(reader, "adb_result", lambda *args: response(
        "100.5 0.0" if args[-1] == "/proc/uptime" else json.dumps(raw)))
    result = reader.read_location_stream_result("phone", "request-1", provider_mode="gps")
    assert result["snapshot_age_seconds"] < 2
    assert result["time_unix_ms"] == 1
    assert result["age_seconds"] > 5


def test_one_shot_waits_through_no_fix_heartbeat_for_real_position(monkeypatch):
    elapsed = [0.0]
    raw = {"status": "no_fix", "request_id": "request-1", "stream_active": True,
           "updated_elapsed_realtime_ms": 100000}
    def adb(*args):
        value = dict(raw)
        if elapsed[0] >= 1:
            value.update(status="ok", provider="network", latitude=31.0,
                         longitude=117.0, accuracy_m=30.0, time_unix_ms=1000)
        return response(json.dumps(value))
    original_time = reader.time
    monkeypatch.setattr(reader, "time", SimpleNamespace(
        monotonic=lambda: elapsed[0], sleep=lambda seconds: elapsed.__setitem__(0, elapsed[0] + seconds),
        strftime=original_time.strftime, time=original_time.time))
    monkeypatch.setattr(reader, "adb_result", adb)
    result = reader._read_request_result("phone", "request-1", 5, "network")
    assert elapsed[0] == 1
    assert result["status"] == "ok" and result["provider"] == "network"
    assert result["source"] == "android_location_manager_network"
