"""GPS-only source and expiry checks without hardware or a live ROS graph."""

import math
import threading
from types import MethodType, SimpleNamespace

import pytest

pytest.importorskip("rclpy")

from sensor_msgs.msg import NavSatStatus

from sensor_hub import phone_gps_node as gps_module
from sensor_hub.phone_gps_node import PhoneGpsNode


NOW = 1_700_000_000.0


def gps_result(**updates):
    result = {
        "status": "ok",
        "provider": "gps",
        "latitude": 31.0,
        "longitude": 121.0,
        "time_unix_ms": int((NOW - 1.0) * 1000),
        "accuracy_m": 10.0,
        "is_fresh": True,
    }
    result.update(updates)
    return result


class CapturedStatus:
    def __init__(self):
        self.calls = []
        self.publish_count = 0

    def set(self, message, level, values=None):
        self.calls.append((message, level, values))

    def publish(self):
        self.publish_count += 1


@pytest.fixture
def fake_node(monkeypatch):
    clock = SimpleNamespace(wall=NOW, monotonic=1000.0)
    # Replace the module's clock reference rather than altering pytest's clock.
    monkeypatch.setattr(
        gps_module,
        "time",
        SimpleNamespace(
            time=lambda: clock.wall,
            monotonic=lambda: clock.monotonic,
        ),
    )
    messages = []
    node = SimpleNamespace(
        max_age_seconds=5.0,
        frame_id="phone_gps",
        serial="test-device",
        fix_pub=SimpleNamespace(publish=messages.append),
        status=CapturedStatus(),
        _publish_lock=threading.RLock(),
        _fix_expires_monotonic=None,
    )
    node._gps_fix_state = PhoneGpsNode._gps_fix_state
    node._time_message = PhoneGpsNode._time_message
    node._publish_result_locked = MethodType(
        PhoneGpsNode._publish_result_locked, node
    )
    node._publish_result = MethodType(PhoneGpsNode._publish_result, node)
    return node, messages, clock


def advance(clock, seconds):
    clock.wall += seconds
    clock.monotonic += seconds


def assert_no_fix(message):
    assert message.status.status == NavSatStatus.STATUS_NO_FIX
    assert message.status.service == 0
    assert math.isnan(message.latitude)
    assert math.isnan(message.longitude)
    assert math.isnan(message.altitude)
    assert message.header.stamp.sec == 0
    assert message.header.stamp.nanosec == 0


def test_fresh_gps_uses_acquisition_time_not_is_fresh_flag():
    result = gps_result(is_fresh=False, accuracy_m=500.0)
    ok, reason, age = PhoneGpsNode._gps_fix_state(result, 5.0, NOW)
    assert ok is True
    assert reason == "gps_fix"
    assert age == pytest.approx(1.0)


@pytest.mark.parametrize(
    "updates,reason",
    [
        ({"provider": "network"}, "non_gps_rejected"),
        ({"provider": ""}, "non_gps_rejected"),
        ({"provider": None}, "non_gps_rejected"),
        ({"status": "unavailable"}, "no_gps"),
        ({"latitude": 90.01}, "invalid_gps"),
        ({"latitude": -90.01}, "invalid_gps"),
        ({"longitude": 180.01}, "invalid_gps"),
        ({"longitude": -180.01}, "invalid_gps"),
        ({"latitude": float("nan")}, "invalid_gps"),
        ({"longitude": float("inf")}, "invalid_gps"),
        ({"latitude": "invalid"}, "invalid_gps"),
        ({"time_unix_ms": None}, "invalid_gps"),
        ({"time_unix_ms": 0}, "invalid_gps"),
        ({"time_unix_ms": -1}, "invalid_gps"),
        ({"time_unix_ms": float("nan")}, "invalid_gps"),
        ({"time_unix_ms": float("inf")}, "invalid_gps"),
        ({"time_unix_ms": "invalid"}, "invalid_gps"),
        ({"time_unix_ms": int((NOW + 0.1) * 1000)}, "invalid_gps_time"),
        (
            {"time_unix_ms": int((NOW - 5.1) * 1000), "is_fresh": True},
            "gps_expired",
        ),
    ],
)
def test_non_gps_or_invalid_measurements_are_rejected(updates, reason):
    ok, actual_reason, _ = PhoneGpsNode._gps_fix_state(
        gps_result(**updates), 5.0, NOW
    )
    assert ok is False
    assert actual_reason == reason


@pytest.mark.parametrize("field", ["latitude", "longitude", "time_unix_ms"])
def test_missing_measurement_fields_are_rejected(field):
    result = gps_result()
    del result[field]
    assert PhoneGpsNode._gps_fix_state(result, 5.0, NOW)[:2] == (
        False,
        "invalid_gps",
    )


def test_missing_provider_is_rejected():
    result = gps_result()
    del result["provider"]
    assert PhoneGpsNode._gps_fix_state(result, 5.0, NOW)[:2] == (
        False,
        "non_gps_rejected",
    )


def test_gps_expiry_boundary_is_based_on_source_timestamp():
    result = gps_result(time_unix_ms=int((NOW - 5.0) * 1000))
    assert PhoneGpsNode._gps_fix_state(result, 5.0, NOW) == (
        True,
        "gps_fix",
        5.0,
    )
    assert PhoneGpsNode._gps_fix_state(result, 5.0, NOW + 0.01)[0] is False


def test_valid_gps_then_network_publishes_explicit_no_fix(fake_node):
    node, messages, _ = fake_node
    result = gps_result()
    node._publish_result(result, node.serial)
    fix = messages[-1]
    assert fix.status.status == NavSatStatus.STATUS_FIX
    assert fix.status.service == NavSatStatus.SERVICE_GPS
    assert fix.latitude == 31.0
    assert fix.longitude == 121.0
    stamp_ns = fix.header.stamp.sec * 1_000_000_000 + fix.header.stamp.nanosec
    assert stamp_ns == result["time_unix_ms"] * 1_000_000
    assert node._fix_expires_monotonic == pytest.approx(1004.0)

    node._publish_result(gps_result(provider="network"), node.serial)
    assert_no_fix(messages[-1])
    assert node._fix_expires_monotonic is None
    assert "rejected" in node.status.calls[-1][0]


def test_repeated_cached_gps_does_not_extend_its_deadline(fake_node):
    node, messages, clock = fake_node
    result = gps_result()
    node._publish_result(result, node.serial)
    expires = node._fix_expires_monotonic
    advance(clock, 2.0)
    node._publish_result(result, node.serial)
    assert node._fix_expires_monotonic == pytest.approx(expires)
    assert messages[-1].status.status == NavSatStatus.STATUS_FIX

    advance(clock, 2.1)
    node._publish_result(result, node.serial)
    assert_no_fix(messages[-1])
    assert node._fix_expires_monotonic is None


def test_watchdog_expires_a_fix_without_another_poll_and_recovers(fake_node):
    node, messages, clock = fake_node
    node._publish_result(gps_result(), node.serial)
    advance(clock, 3.9)
    PhoneGpsNode._publish_status(node)
    assert len(messages) == 1
    assert node.status.publish_count == 1

    advance(clock, 0.2)
    PhoneGpsNode._publish_status(node)
    assert len(messages) == 2
    assert_no_fix(messages[-1])
    assert node._fix_expires_monotonic is None
    assert node.status.publish_count == 2

    # A late ADB result must not resurrect the old GPS measurement.
    node._publish_result(gps_result(), node.serial)
    assert_no_fix(messages[-1])

    fresh = gps_result(time_unix_ms=int((clock.wall - 0.2) * 1000))
    node._publish_result(fresh, node.serial)
    assert messages[-1].status.status == NavSatStatus.STATUS_FIX
    assert node._fix_expires_monotonic > clock.monotonic


def test_no_fix_is_invalid_in_existing_buffer_timestamp_logic(fake_node):
    from sensor_hub.buffer_manager import BufferManager
    from sensor_hub.ring_buffer import RingBuffer

    node, messages, _ = fake_node
    buffer = RingBuffer(name="phone_gps", capacity=4, sample_hz=0)
    manager = SimpleNamespace(
        _collection_active=True,
        _timestamp_sources={"phone_gps": "auto"},
        _quality={
            "phone_gps": {
                "timestamp_zero_count": 0,
                "timestamp_regression_count": 0,
            }
        },
        _last_sensor_ns={},
        _errors={},
        _no_fix_streams=set(),
        buffers={"phone_gps": buffer},
    )
    node._publish_result(gps_result(), node.serial)
    BufferManager._callback(
        manager, messages[-1], "phone_gps", "/sensors/phone/gps/fix"
    )
    assert buffer.latest().valid is True

    node._publish_result(gps_result(provider="network"), node.serial)
    BufferManager._callback(
        manager, messages[-1], "phone_gps", "/sensors/phone/gps/fix"
    )
    assert buffer.latest().valid is False
    assert manager._quality["phone_gps"]["timestamp_zero_count"] == 0
    assert manager._errors["phone_gps"] == "no valid GPS fix"
