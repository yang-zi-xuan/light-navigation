"""STOP/START protocol integration through actual unbound callbacks."""
import threading
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

from sensor_hub import lifecycle_node, supervisor_node
from sensor_hub.buffer_manager import BufferManager
from sensor_hub.lifecycle_node import LifecycleNode
from sensor_hub.supervisor_node import SupervisorNode
from sensor_hub_msgs.msg import SystemCommand


def test_stop_pauses_without_shutdown_and_start_opens_new_readiness_window(monkeypatch):
    clock = SimpleNamespace(now=100.0, wall_ns=1_700_000_000_000_000_000)
    fake_time = SimpleNamespace(monotonic=lambda: clock.now, time_ns=lambda: clock.wall_ns)
    monkeypatch.setattr(lifecycle_node, "time", fake_time)
    monkeypatch.setattr(supervisor_node, "time", fake_time)
    supervisor = SimpleNamespace(
        _collection_active=True, _ready=True, _failed=False, _fresh_after_ns=0,
        _stream_states={}, _unhealthy_since={"depth_image": 99.0},
        started=0.0, stale_after=2.0, startup_timeout=60.0, recovery_timeout=8.0,
        streams={"depth_image": {"required": True, "driver": "realsense"}},
        drivers={"realsense": {"required": True, "startup_timeout_sec": 20.0}},
        status=SimpleNamespace(set=lambda *a: None, publish=lambda: None),
        get_logger=lambda: SimpleNamespace(fatal=lambda *a: None),
    )
    buffer = SimpleNamespace(
        _collection_active=True,
        get_logger=lambda: SimpleNamespace(info=lambda *a: None),
    )
    lifecycle = SimpleNamespace(
        _lock=threading.RLock(), _active=True, _session_id="old-session",
        _session_start_ns=clock.wall_ns, _new_session_id=lambda: "new-session",
        _request_id=LifecycleNode._request_id, _publish_status=lambda: None,
    )

    def publish_active():
        message = SimpleNamespace(data=lifecycle._active)
        BufferManager._on_active(buffer, message)
        SupervisorNode._on_active(supervisor, message)

    lifecycle._publish_active = publish_active
    LifecycleNode._on_command(lifecycle, SimpleNamespace(command=SystemCommand.STOP, request_id="stop"))
    assert not buffer._collection_active
    assert not supervisor._collection_active
    assert supervisor._unhealthy_since == {}
    clock.now += 100
    clock.wall_ns += 100_000_000_000
    SupervisorNode._check(supervisor)  # No SystemExit despite an arbitrarily long pause.

    LifecycleNode._on_command(lifecycle, SimpleNamespace(command=SystemCommand.START, request_id="start"))
    assert buffer._collection_active and supervisor._collection_active
    assert lifecycle._session_id == "new-session"
    assert lifecycle._session_start_ns == clock.wall_ns
    assert supervisor.started == clock.now
    assert not supervisor._ready
    assert supervisor._unhealthy_since == {}
    SupervisorNode._check(supervisor)  # Resume is waiting, rather than immediately failing.
