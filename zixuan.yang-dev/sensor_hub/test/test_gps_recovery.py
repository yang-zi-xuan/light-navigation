"""GPS helper recovery and optional uncertainty without ADB or ROS nodes."""
import math
import sys
import threading
from types import MethodType, ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")

from sensor_msgs.msg import NavSatFix, NavSatStatus
from sensor_hub import phone_gps_node as gps_module
from sensor_hub.phone_gps_node import PhoneGpsNode


NOW = 1_700_000_000.0


@pytest.fixture
def gps(monkeypatch, tmp_path):
    clock = SimpleNamespace(elapsed=0.0)
    monkeypatch.syspath_prepend(str(tmp_path))
    monkeypatch.setattr(gps_module, "time", SimpleNamespace(
        time=lambda: NOW + clock.elapsed, monotonic=lambda: clock.elapsed))
    monkeypatch.setattr(gps_module, "repo_root", lambda: tmp_path)
    parent = ModuleType("phone_gps")
    parent.__path__ = []
    helper = ModuleType("phone_gps.read_gps")
    helper.start_location_stream = Mock(side_effect=lambda *args: "request-" + str(helper.start_location_stream.call_count))
    helper.read_location_stream_result = Mock(return_value={"status": "provider_disabled"})
    helper.find_serial = Mock(return_value="fake-phone")
    helper.read_location = Mock(side_effect=AssertionError("unexpected one-shot device request"))
    monkeypatch.setitem(sys.modules, "phone_gps", parent)
    monkeypatch.setitem(sys.modules, "phone_gps.read_gps", helper)
    messages = []
    node = SimpleNamespace(
        serial="fake-phone", continuous=True, source="gps", timeout=60, accuracy=10.0,
        poll_seconds=2.0, max_age_seconds=5.0, frame_id="phone_gps",
        retry_initial_seconds=5.0, retry_max_seconds=60.0,
        stream_start_grace_seconds=72.0, stream_stale_after_sec=180.0,
        _stream_request_id=None, _stream_serial=None, _stream_started_monotonic=None,
        _stream_last_valid_monotonic=None, _next_retry_monotonic=0.0,
        _retry_delay_seconds=5.0, _inflight=False, _last_result=None,
        _lock=threading.Lock(), _publish_lock=threading.RLock(), _fix_expires_monotonic=None,
        fix_pub=SimpleNamespace(publish=messages.append), status=SimpleNamespace(set=Mock()),
    )
    for name in ("_poll", "_stream_needs_restart", "_schedule_stream_retry", "_publish_result", "_publish_result_locked"):
        setattr(node, name, MethodType(getattr(PhoneGpsNode, name), node))
    node._gps_fix_state = PhoneGpsNode._gps_fix_state
    node._time_message = PhoneGpsNode._time_message
    return node, helper, clock, messages


def fresh(clock, **updates):
    result = dict(status="ok", provider="gps", latitude=31.0, longitude=121.0,
                  time_unix_ms=int((NOW + clock.elapsed - 1.0) * 1000), accuracy_m=10.0)
    result.update(updates)
    return result


@pytest.mark.parametrize("status", ["provider_disabled", "permission_denied", "request_failed", "unavailable"])
def test_terminal_result_retries_after_backoff_and_recovers(gps, status):
    node, helper, clock, messages = gps
    helper.read_location_stream_result.return_value = {"status": status}
    node._poll()
    assert node._stream_request_id is None
    assert node._next_retry_monotonic == 5.0
    assert messages[-1].status.status == NavSatStatus.STATUS_NO_FIX
    clock.elapsed = 4.9
    node._poll()
    assert helper.start_location_stream.call_count == 1
    clock.elapsed = 5.0
    helper.read_location_stream_result.return_value = fresh(clock)
    node._poll()
    assert helper.start_location_stream.call_count == 2
    assert node._stream_request_id == "request-2"
    assert messages[-1].status.status == NavSatStatus.STATUS_FIX
    assert node._retry_delay_seconds == 5.0
    assert all(call.args[-1] == "gps" for call in helper.start_location_stream.call_args_list)


def test_repeated_failures_double_delay_and_cap_it(gps):
    node, helper, clock, _ = gps
    for now, wait in [(0, 5), (5, 10), (15, 20), (35, 40), (75, 60), (135, 60)]:
        clock.elapsed = now
        node._poll()
        assert node._next_retry_monotonic == now + wait
        starts = helper.start_location_stream.call_count
        clock.elapsed = now + wait - 0.1
        node._poll()
        assert helper.start_location_stream.call_count == starts


def test_missing_initial_file_waits_for_android_timeout_then_retries(gps):
    node, helper, clock, messages = gps
    helper.read_location_stream_result.return_value = {"status": "host_timeout"}
    node._poll()
    clock.elapsed = 70.0
    node._poll()
    assert helper.start_location_stream.call_count == 1
    assert node._stream_request_id == "request-1"
    clock.elapsed = 72.0
    node._poll()
    assert node._stream_request_id is None
    clock.elapsed = 77.0
    helper.read_location_stream_result.return_value = fresh(clock)
    node._poll()
    assert helper.start_location_stream.call_count == 2
    assert messages[-1].status.status == NavSatStatus.STATUS_FIX


def test_cached_result_from_dead_helper_eventually_restarts(gps):
    node, helper, clock, messages = gps
    helper.read_location_stream_result.return_value = fresh(clock)
    node._poll()
    clock.elapsed = 6.0
    node._poll()
    assert messages[-1].status.status == NavSatStatus.STATUS_NO_FIX
    assert helper.start_location_stream.call_count == 1
    clock.elapsed = 180.0
    node._poll()
    assert node._stream_request_id is None


def test_live_no_fix_stream_never_reopens_map_and_recovers_position(gps):
    node, helper, clock, messages = gps
    for now in (0.0, 180.0, 360.0, 3600.0):
        clock.elapsed = now
        helper.read_location_stream_result.return_value = {
            "status": "no_fix", "stream_active": True,
            "updated_elapsed_realtime_ms": 100000 + int(now * 1000),
            "snapshot_age_seconds": 0.5,
        }
        node._poll()
        assert helper.start_location_stream.call_count == 1
        assert node._stream_request_id == "request-1"
        assert messages[-1].status.status == NavSatStatus.STATUS_NO_FIX
    helper.read_location_stream_result.return_value = fresh(
        clock, stream_active=True, updated_elapsed_realtime_ms=3700000,
        snapshot_age_seconds=0.25)
    node._poll()
    assert helper.start_location_stream.call_count == 1
    assert messages[-1].status.status == NavSatStatus.STATUS_FIX


@pytest.mark.parametrize("age,active", [(180.0, True), (0.5, False)])
def test_dead_or_stopped_stream_recovers_without_requiring_valid_fix(gps, age, active):
    node, helper, clock, messages = gps
    helper.read_location_stream_result.return_value = {
        "status": "no_fix", "stream_active": active,
        "updated_elapsed_realtime_ms": 100000, "snapshot_age_seconds": age,
    }
    node._poll()
    assert node._stream_request_id is None
    assert node._next_retry_monotonic == 5.0
    clock.elapsed = 5.0
    helper.read_location_stream_result.return_value.update(
        stream_active=True, snapshot_age_seconds=0.1)
    node._poll()
    assert helper.start_location_stream.call_count == 2
    assert node._stream_request_id == "request-2"
    assert messages[-1].status.status == NavSatStatus.STATUS_NO_FIX


def test_fresh_stream_heartbeat_cannot_refresh_old_gps_coordinates(gps):
    node, helper, clock, messages = gps
    helper.read_location_stream_result.return_value = fresh(
        clock, stream_active=True, updated_elapsed_realtime_ms=100000,
        snapshot_age_seconds=0.1)
    node._poll()
    clock.elapsed = 300.0
    node._poll()
    assert helper.start_location_stream.call_count == 1
    assert messages[-1].status.status == NavSatStatus.STATUS_NO_FIX


def test_adb_exception_also_obeys_backoff(gps):
    node, helper, clock, messages = gps
    helper.start_location_stream.side_effect = RuntimeError("ADB offline")
    node._poll()
    assert node._next_retry_monotonic == 5.0
    assert messages[-1].status.status == NavSatStatus.STATUS_NO_FIX
    clock.elapsed = 1.0
    node._poll()
    assert helper.start_location_stream.call_count == 1


@pytest.mark.parametrize("accuracy", [None, "bad", float("nan"), float("inf"), -1.0])
def test_optional_accuracy_does_not_reject_valid_gps(gps, accuracy):
    node, _, clock, messages = gps
    node._publish_result(fresh(clock, accuracy_m=accuracy, altitude_m=None), node.serial)
    fix = messages[-1]
    assert fix.status.status == NavSatStatus.STATUS_FIX
    assert math.isnan(fix.altitude)
    assert fix.position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN
    assert list(fix.position_covariance) == [0.0] * 9


def test_horizontal_accuracy_does_not_invent_vertical_uncertainty(gps):
    node, _, clock, messages = gps
    node._publish_result(fresh(clock, accuracy_m=12.0, altitude_m=10.0), node.serial)
    assert messages[-1].position_covariance_type == NavSatFix.COVARIANCE_TYPE_UNKNOWN
    assert messages[-1].position_covariance[8] == 0.0


def test_independent_vertical_accuracy_can_complete_covariance(gps):
    node, _, clock, messages = gps
    node._publish_result(fresh(clock, accuracy_m=12.0, vertical_accuracy_m=4.0, altitude_m=10.0), node.serial)
    fix = messages[-1]
    assert fix.position_covariance_type == NavSatFix.COVARIANCE_TYPE_APPROXIMATED
    assert [fix.position_covariance[index] for index in (0, 4, 8)] == [144.0, 144.0, 16.0]
