"""Health checks with a fake clock and no live ROS nodes."""
import json
from pathlib import Path
from types import MethodType, SimpleNamespace

import pytest

pytest.importorskip("rclpy")

from sensor_hub import supervisor_node
from sensor_hub.config import active_streams, load_yaml, validate_config
from sensor_hub.supervisor_node import SupervisorNode


class CapturedStatus:
    def __init__(self):
        self.calls = []

    def set(self, *args):
        self.calls.append(args)

    def publish(self):
        pass


@pytest.fixture
def supervisor(monkeypatch):
    clock = SimpleNamespace(now=100.0, wall_ns=1_700_000_000_000_000_000)
    monkeypatch.setattr(supervisor_node, "time", SimpleNamespace(
        monotonic=lambda: clock.now, time_ns=lambda: clock.wall_ns,
    ))
    node = SimpleNamespace(
        started=clock.now, stale_after=2.0, startup_timeout=60.0, recovery_timeout=8.0,
        streams={"depth_image": {"required": True, "driver": "realsense"}},
        drivers={"realsense": {"required": True, "startup_timeout_sec": 20.0}},
        _stream_states={}, _failed=False, _collection_active=True, _direct_streams=set(),
        _ready=False, _fresh_after_ns=0, _unhealthy_since={}, status=CapturedStatus(),
        get_logger=lambda: SimpleNamespace(fatal=lambda *args: None),
    )
    node.check = MethodType(SupervisorNode._check, node)
    node.callback = MethodType(SupervisorNode._callback, node)
    node.active = MethodType(SupervisorNode._on_active, node)
    return node, clock


def diagnostic(clock, age=0.1, valid=True, receive_ns=None, stream="depth_image", size=1):
    values = {
        "size": size, "latest_age_seconds": age, "latest_valid": valid,
        "latest_receive_timestamp_ns": clock.wall_ns if receive_ns is None else receive_ns,
    }
    return SimpleNamespace(status=[SimpleNamespace(
        name="sensor_hub/buffer/" + stream, level=0, message="receiving",
        values=[SimpleNamespace(key=key, value=json.dumps(value)) for key, value in values.items()],
    )])


def advance(clock, seconds):
    clock.now += seconds
    clock.wall_ns += int(seconds * 1_000_000_000)


def test_diagnostic_silence_expires_previously_healthy_stream(supervisor):
    node, clock = supervisor
    node.callback(diagnostic(clock))
    node.check()
    assert node._ready
    advance(clock, 2.0)
    node.check()
    assert node.status.calls[-1][2]["phase"] == "recovery"
    assert node.status.calls[-1][2]["stale_streams"] == "depth_image"
    assert "healthy" not in node.status.calls[-1][0].replace("unhealthy", "")
    advance(clock, 8.1)
    with pytest.raises(SystemExit) as error:
        node.check()
    assert error.value.code == 2
    assert node.status.calls[-1][2]["stale_streams"] == "depth_image"


def test_paused_collection_never_fails_for_old_buffers(supervisor):
    node, clock = supervisor
    node.callback(diagnostic(clock))
    node.check()
    node.active(SimpleNamespace(data=False))
    advance(clock, 3600)
    node.callback(diagnostic(clock, age=3600.0))
    node.check()
    assert node.status.calls[-1][0] == "collection paused"
    assert not node._failed


def test_resume_resets_grace_and_requires_post_resume_data(supervisor):
    node, clock = supervisor
    node.callback(diagnostic(clock))
    node.check()
    old_receive_ns = clock.wall_ns
    node.active(SimpleNamespace(data=False))
    advance(clock, 30)
    node.active(SimpleNamespace(data=True))
    assert node.started == clock.now
    assert node._stream_states == {}
    assert not node._ready
    # Fresh-looking diagnostic metadata must not reuse a previous session's sample.
    node.callback(diagnostic(clock, age=0, receive_ns=old_receive_ns))
    node.check()
    assert not node._ready
    assert node.status.calls[-1][2]["missing_streams"] == "depth_image"
    advance(clock, 19)
    node.check()  # New startup grace has not elapsed.
    advance(clock, 1)
    with pytest.raises(SystemExit):
        node.check()


def test_resume_can_recover_and_repeated_start_does_not_extend_grace(supervisor):
    node, clock = supervisor
    node.active(SimpleNamespace(data=False))
    advance(clock, 20)
    node.active(SimpleNamespace(data=True))
    started = node.started
    advance(clock, 1)
    node.active(SimpleNamespace(data=True))
    assert node.started == started
    node.callback(diagnostic(clock))
    node.check()
    assert node._ready
    assert node.status.calls[-1][0] == "all required streams healthy"


def test_initial_missing_stream_respects_driver_startup_timeout(supervisor):
    node, clock = supervisor
    advance(clock, 19.9)
    node.check()
    assert not node._failed
    advance(clock, 0.2)
    with pytest.raises(SystemExit):
        node.check()


def test_stream_specific_stale_threshold_is_respected(supervisor):
    node, clock = supervisor
    node.streams["depth_image"]["stale_after_sec"] = 5.0
    node.callback(diagnostic(clock, age=3.0))
    node.check()
    assert node._ready
    assert node.status.calls[-1][2]["stale_streams"] == ""
    advance(clock, 2.1)
    node.check()
    assert node.status.calls[-1][2]["stale_streams"] == "depth_image"


def test_invalid_required_stream_fails_after_recovery_timeout(supervisor):
    node, clock = supervisor
    node.callback(diagnostic(clock))
    node.check()
    node.callback(diagnostic(clock, valid=False))
    node.check()
    advance(clock, 7.9)
    node.check()
    assert not node._failed
    advance(clock, 0.2)
    with pytest.raises(SystemExit):
        node.check()
    values = node.status.calls[-1][2]
    assert values["expired_runtime_streams"] == "depth_image"
    assert values["expired_startup_streams"] == ""
    assert values["startup_elapsed_seconds"] is None


@pytest.mark.parametrize("failure", ["stale", "invalid", "missing"])
def test_three_second_runtime_problem_can_recover_without_exit(supervisor, failure):
    node, clock = supervisor
    node.callback(diagnostic(clock))
    node.check()
    # Process uptime does not consume the recovery grace.
    advance(clock, 3600)
    node.callback(diagnostic(
        clock, age=3.0 if failure == "stale" else 0.1,
        valid=failure != "invalid", size=0 if failure == "missing" else 1,
    ))
    node.check()
    assert node._unhealthy_since == {"depth_image": clock.now}
    assert node.status.calls[-1][2]["phase"] == "recovery"
    advance(clock, 3.0)
    node.callback(diagnostic(clock))
    node.check()
    assert node._unhealthy_since == {}
    assert node.status.calls[-1][0] == "all required streams healthy"
    assert not node._failed


def test_recovery_deadlines_are_independent_for_each_stream(supervisor):
    node, clock = supervisor
    node.streams["g1_imu"] = {"required": True, "driver": "unitree"}
    node.callback(diagnostic(clock))
    node.callback(diagnostic(clock, stream="g1_imu"))
    node.check()
    node.callback(diagnostic(clock, valid=False, stream="g1_imu"))
    node.check()
    advance(clock, 3.0)
    node.callback(diagnostic(clock, stream="g1_imu"))
    node.callback(diagnostic(clock, valid=False))
    node.check()
    assert set(node._unhealthy_since) == {"depth_image"}
    advance(clock, 5.1)
    node.callback(diagnostic(clock, stream="g1_imu"))
    node.check()  # The first stream's old deadline must not kill the second.
    assert not node._failed
    advance(clock, 3.0)
    node.callback(diagnostic(clock, stream="g1_imu"))
    with pytest.raises(SystemExit):
        node.check()
    assert node.status.calls[-1][2]["expired_runtime_streams"] == "depth_image"


def test_pause_and_resume_discard_runtime_recovery_deadlines(supervisor):
    node, clock = supervisor
    node.callback(diagnostic(clock))
    node.check()
    node.callback(diagnostic(clock, valid=False))
    node.check()
    assert node._unhealthy_since
    node.active(SimpleNamespace(data=False))
    assert node._unhealthy_since == {}
    advance(clock, 1000)
    node.check()
    node.active(SimpleNamespace(data=True))
    assert not node._ready and not node._unhealthy_since
    node.check()  # No stale runtime deadline survives into the new session.
    node.callback(diagnostic(clock))
    node.check()
    node.callback(diagnostic(clock, valid=False))
    node.check()
    assert node._unhealthy_since == {"depth_image": clock.now}


def test_delayed_diagnostic_cannot_make_old_data_look_fresh(supervisor):
    node, clock = supervisor
    node.callback(diagnostic(clock, age=0.1, receive_ns=clock.wall_ns - 10_000_000_000))
    node.check()
    assert not node._ready
    assert node.status.calls[-1][2]["stale_streams"] == "depth_image"


@pytest.mark.parametrize("age", [float("nan"), float("inf"), -1.0])
def test_invalid_reported_age_cannot_be_healthy(supervisor, age):
    node, clock = supervisor
    node.callback(diagnostic(clock, age=age))
    node.check()
    assert not node._ready
    assert node.status.calls[-1][2]["stale_streams"] == "depth_image"


def direct_phone(supervisor):
    node, clock = supervisor
    node._direct_streams = {"phone_image"}
    node.streams = {"phone_image": {"required": True, "driver": "phone"}}
    node.drivers = {"phone": {"required": True, "startup_timeout_sec": 30}}
    node.phone = MethodType(SupervisorNode._on_phone_status, node)
    return node, clock


def phone_diagnostic(clock, age=0.1, count=1, phase="receiving", stamp=None):
    values = {"published_count": count, "latest_age_seconds": age, "phase": phase,
              "last_publish_timestamp_ns": clock.wall_ns if stamp is None else stamp}
    return SimpleNamespace(status=[SimpleNamespace(name="sensor_hub/phone_camera", level=0, message=phase,
        values=[SimpleNamespace(key=k, value=json.dumps(v)) for k, v in values.items()])])


def test_direct_image_health_ignores_empty_retained_ring(supervisor):
    node, clock = direct_phone(supervisor)
    node.phone(phone_diagnostic(clock))
    node.callback(diagnostic(clock, stream="phone_image", size=0))
    node.check()
    assert node._ready and node.status.calls[-1][0] == "all required streams healthy"


def test_direct_image_diagnostic_silence_still_expires(supervisor):
    node, clock = direct_phone(supervisor)
    node.phone(phone_diagnostic(clock))
    node.check()
    advance(clock, 3)
    node.check()
    assert node.status.calls[-1][2]["phase"] == "recovery"
    advance(clock, 8)
    with pytest.raises(SystemExit):
        node.check()


def test_direct_image_delayed_diagnostic_cannot_mask_old_publication(supervisor):
    node, clock = direct_phone(supervisor)
    node.phone(phone_diagnostic(clock, stamp=clock.wall_ns - 10_000_000_000))
    node.check()
    assert not node._ready
    assert node.status.calls[-1][2]["stale_streams"] == "phone_image"


def test_direct_image_resume_requires_a_post_resume_publication(supervisor):
    node, clock = direct_phone(supervisor)
    old = clock.wall_ns
    node.phone(phone_diagnostic(clock))
    node.check()
    node.active(SimpleNamespace(data=False))
    advance(clock, 10)
    node.active(SimpleNamespace(data=True))
    node.phone(phone_diagnostic(clock, stamp=old))
    node.check()
    assert not node._ready
    node.phone(phone_diagnostic(clock))
    node.check()
    assert node._ready


@pytest.mark.parametrize("values", [{"count": 0}, {"phase": "reconnecting"}, {"stamp": 0}])
def test_direct_image_requires_actual_published_frame(supervisor, values):
    node, clock = direct_phone(supervisor)
    node.phone(phone_diagnostic(clock, **values))
    node.check()
    assert not node._ready


def test_ordinary_publications_cannot_mask_a_missing_hd_channel(supervisor):
    node, clock = direct_phone(supervisor)
    node._direct_streams.add("phone_image_hd")
    node.streams["phone_image_hd"] = {"required": True, "driver": "phone"}
    node.phone(phone_diagnostic(clock))
    node.check()
    assert not node._ready
    assert node.status.calls[-1][2]["missing_streams"] == "phone_image_hd"


def test_hd_and_ordinary_health_are_tracked_independently(supervisor):
    node, clock = direct_phone(supervisor)
    node._direct_streams.add("phone_image_hd")
    node.streams["phone_image_hd"] = {"required": True, "driver": "phone"}
    message = phone_diagnostic(clock)
    message.status[0].values += [SimpleNamespace(key=k,value=json.dumps(v)) for k,v in {
        "hd_published_count":1,"hd_last_publish_timestamp_ns":clock.wall_ns,"hd_latest_age_seconds":.1}.items()]
    node.phone(message)
    node.check()
    assert node._ready
    advance(clock,3)
    # New ordinary frames do not renew the last HD frame's age.
    message=phone_diagnostic(clock)
    message.status[0].values += [SimpleNamespace(key=k,value=json.dumps(v)) for k,v in {
        "hd_published_count":1,"hd_last_publish_timestamp_ns":clock.wall_ns-3_000_000_000,"hd_latest_age_seconds":3.}.items()]
    node.phone(message);node.check()
    assert node.status.calls[-1][2]["stale_streams"] == "phone_image_hd"


@pytest.fixture
def navigation(supervisor):
    node, clock = supervisor
    config = load_yaml(Path(__file__).resolve().parents[1] / "config/sensors_g1_15_navigation.yaml")
    node.streams = active_streams(config)
    node.drivers = config["drivers"]
    node._direct_streams = {name for name, spec in node.streams.items()
                            if spec.get("buffer", {}).get("enabled", True) is False}
    node.phone = MethodType(SupervisorNode._on_phone_status, node)
    return node, clock


def publish_navigation(node, clock, streams=("depth_image", "odometry")):
    for name in streams:
        node.callback(diagnostic(clock, stream=name))


def publish_both_phone_images(node, clock):
    report = phone_diagnostic(clock)
    metrics = report.status[0].values
    metrics.extend(SimpleNamespace(key="hd_" + item.key, value=item.value)
                   for item in list(metrics) if item.key != "phase")
    node.phone(report)


def test_navigation_can_start_without_phone_and_recover_from_later_disconnect(navigation):
    node, clock = navigation
    publish_navigation(node, clock)
    node.check()
    advance(clock, 45)  # Exceeds the phone driver's startup deadline.
    publish_navigation(node, clock)
    node.check()
    _, level, values = node.status.calls[-1]
    assert level == supervisor_node.DiagnosticStatus.WARN
    assert values["phase"] == "degraded"
    assert values["missing_streams"] == values["degraded_streams"] == "phone_image,phone_image_hd"
    assert set(values["required_streams"].split(",")) == {"depth_image", "odometry", "phone_image", "phone_image_hd"}

    node.phone(phone_diagnostic(clock))
    node.check()
    assert node.status.calls[-1][2]["degraded_streams"] == "phone_image_hd"
    publish_both_phone_images(node, clock)
    node.check()
    _, level, values = node.status.calls[-1]
    assert level == supervisor_node.DiagnosticStatus.OK and values["phase"] == "running"
    assert not values["degraded_streams"]

    advance(clock, 6)
    publish_navigation(node, clock)
    node.check()
    advance(clock, 9)  # Both previously healthy images stay stale past runtime recovery.
    publish_navigation(node, clock)
    node.check()
    _, level, values = node.status.calls[-1]
    assert level == supervisor_node.DiagnosticStatus.WARN and values["phase"] == "degraded"
    assert values["stale_streams"] == values["degraded_streams"] == "phone_image,phone_image_hd"
    publish_both_phone_images(node, clock)
    node.check()
    assert node.status.calls[-1][1] == supervisor_node.DiagnosticStatus.OK


@pytest.mark.parametrize("failed,remaining", [("depth_image", "odometry"), ("odometry", "depth_image")])
@pytest.mark.parametrize("runtime", [False, True])
def test_navigation_keeps_strict_deadlines_while_phone_is_absent(navigation, failed, remaining, runtime):
    node, clock = navigation
    if runtime:
        publish_navigation(node, clock)
        node.check()
        advance(clock, 3)
        publish_navigation(node, clock, [remaining])
        node.check()
        advance(clock, node.recovery_timeout)
    else:
        advance(clock, 21)
    publish_navigation(node, clock, [remaining])
    with pytest.raises(SystemExit) as error:
        node.check()
    assert error.value.code == 2
    values = node.status.calls[-1][2]
    assert values["expired_runtime_streams" if runtime else "expired_startup_streams"] == failed
    assert values["degraded_streams"] == "phone_image,phone_image_hd"


def test_timeout_policy_requires_a_boolean():
    with pytest.raises(ValueError, match="fail_on_stream_timeout must be boolean"):
        validate_config({"drivers": {"phone": {"fail_on_stream_timeout": "false"}}})
