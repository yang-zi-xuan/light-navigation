import time
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticStatus
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

from sensor_hub.buffer_manager import BufferManager
from sensor_hub.config import validate_config
from sensor_hub.messages import SampleMeta
from sensor_hub.ring_buffer import RingBuffer


def manager_for(stream="phone_gps"):
    messages = []
    manager = SimpleNamespace(
        _collection_active=True,
        _timestamp_sources={stream: "auto"},
        _quality={stream: {"timestamp_zero_count": 0, "timestamp_regression_count": 0}},
        _last_sensor_ns={},
        _errors={},
        _no_fix_streams=set(),
        _unbuffered_streams=set(),
        _streams={stream: {"stale_after_sec": 5.0}},
        _stale_after=2.0,
        buffers={stream: RingBuffer(stream, capacity=4, sample_hz=0)},
        _status_pub=SimpleNamespace(publish=messages.append),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time())),
    )
    return manager, messages


def gps_fix(status=NavSatStatus.STATUS_FIX, service=NavSatStatus.SERVICE_GPS, stamp=100):
    message = NavSatFix()
    message.status.status = status
    message.status.service = service
    message.header.stamp.sec = stamp
    message.latitude = 31.0
    message.longitude = 121.0
    return message


def receive(manager, message):
    BufferManager._callback(manager, message, "phone_gps", "/sensors/phone/gps/fix")


def test_missing_gps_is_invalid_but_not_a_timestamp_format_failure():
    manager, messages = manager_for()
    fix = gps_fix(status=NavSatStatus.STATUS_NO_FIX, service=0, stamp=0)
    fix.latitude = fix.longitude = float("nan")
    receive(manager, fix)
    assert manager.buffers["phone_gps"].latest().valid is False
    assert manager._quality["phone_gps"]["timestamp_zero_count"] == 0
    BufferManager.publish_status(manager)
    status = messages[-1].status[0]
    assert status.level == DiagnosticStatus.WARN
    assert status.message == "no valid GPS fix"


@pytest.mark.parametrize("kind", ["network", "out_of_range", "nonfinite"])
def test_rejected_coordinates_do_not_poison_later_valid_timestamps(kind):
    manager, _ = manager_for()
    bad = gps_fix(stamp=9999)
    if kind == "network":
        bad.status.service = 0
    elif kind == "out_of_range":
        bad.latitude = 95.0
    else:
        bad.longitude = float("inf")
    receive(manager, bad)
    assert manager.buffers["phone_gps"].latest().valid is False
    assert "phone_gps" not in manager._last_sensor_ns
    receive(manager, gps_fix(stamp=100))
    assert manager.buffers["phone_gps"].latest().valid is True


def test_valid_gps_recovers_from_expected_no_fix_warning():
    manager, messages = manager_for()
    receive(manager, gps_fix(status=NavSatStatus.STATUS_NO_FIX, service=0, stamp=0))
    receive(manager, gps_fix())
    BufferManager.publish_status(manager)
    assert manager.buffers["phone_gps"].latest().valid is True
    assert messages[-1].status[0].level == DiagnosticStatus.OK
    assert "phone_gps" not in manager._errors


def test_stale_buffer_is_reported_and_intentional_pause_is_distinct():
    manager, messages = manager_for("imu")
    stamp = time.time_ns() - 10_000_000_000
    manager.buffers["imu"].append(
        Imu(), SampleMeta("/imu", "sensor_msgs/msg/Imu", stamp, stamp, 0)
    )
    BufferManager.publish_status(manager)
    assert messages[-1].status[0].level == DiagnosticStatus.WARN
    assert messages[-1].status[0].message == "data stream is stale"
    manager._collection_active = False
    BufferManager.publish_status(manager)
    assert messages[-1].status[0].level == DiagnosticStatus.OK
    assert messages[-1].status[0].message == "collection paused"


@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf")])
def test_invalid_buffer_watchdog_timeout_is_rejected(value):
    with pytest.raises(ValueError, match="stale_after_sec"):
        validate_config({"buffer_manager": {"stale_after_sec": value}})
