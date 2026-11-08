"""CLI ownership and lifetime checks without starting ROS processes."""
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")

from sensor_hub import stream_cli
from sensor_hub.config import load_yaml


@pytest.fixture(autouse=True)
def full_profile_for_node_ownership_tests(monkeypatch):
    """Node reuse is tested independently of the phone-only default policy."""
    config = load_yaml(Path(__file__).resolve().parents[1] / "config/sensors_full.yaml")
    monkeypatch.setattr(stream_cli, "load_yaml", lambda _: config)


@pytest.mark.parametrize("standalone", [False, True])
@pytest.mark.parametrize("stream", [name for name in stream_cli.STREAM_NODES if name not in {"phone_image_hd", "pocket3_image", "pocket3_image_hd", "pocket3_image_low", "pocket3_state",
                                                                                    "pocket4_image_hd", "pocket4_image_low", "pocket4_state"}])
def test_existing_launch_and_standalone_nodes_are_reused(monkeypatch, stream, standalone):
    executables = list(stream_cli.STREAM_NODES[stream]) + ["buffer_manager"]
    names = {
        stream_cli.ROS_NODE_NAMES[name] if standalone else name
        for name in executables
    }
    monkeypatch.setattr(stream_cli, "repo_root", lambda: Path("/project"))
    monkeypatch.setattr(stream_cli, "_node_names", lambda _: names)
    monkeypatch.setattr(stream_cli, "_service_names", lambda _: {"/sensors/buffer/get"})
    monkeypatch.setattr(stream_cli.subprocess, "Popen", lambda *a, **k: pytest.fail("duplicate process"))
    assert stream_cli._start_stream_nodes(stream, "ros2") == []


def test_existing_buffer_service_is_reused_with_custom_node_name(monkeypatch):
    monkeypatch.setattr(stream_cli, "repo_root", lambda: Path("/project"))
    monkeypatch.setattr(stream_cli, "_node_names", lambda _: {"phone_gps_node", "custom_buffer"})
    monkeypatch.setattr(stream_cli, "_service_names", lambda _: {"/sensors/buffer/get"})
    monkeypatch.setattr(stream_cli.subprocess, "Popen", lambda *a, **k: pytest.fail("duplicate process"))
    assert stream_cli._start_stream_nodes("phone_gps", "ros2") == []


def test_failed_discovery_does_not_assume_graph_is_empty(monkeypatch):
    monkeypatch.setattr(
        stream_cli.subprocess, "run",
        lambda *a, **k: SimpleNamespace(returncode=1, stdout=""),
    )
    monkeypatch.setattr(stream_cli.subprocess, "Popen", lambda *a, **k: pytest.fail("unsafe startup"))
    with pytest.raises(RuntimeError, match="inspect existing ROS nodes"):
        stream_cli._start_stream_nodes("depth_image", "ros2")


@pytest.fixture
def read_environment(monkeypatch):
    clock = SimpleNamespace(now=0.0)
    state = SimpleNamespace(calls=0, destroyed=False, cleaned=None)
    monkeypatch.setattr(stream_cli, "time", SimpleNamespace(
        monotonic=lambda: clock.now,
        sleep=lambda _: setattr(clock, "now", clock.now + 31.0),
    ))
    monkeypatch.setattr(stream_cli.shutil, "which", lambda _: "ros2")
    monkeypatch.setattr(stream_cli, "_start_stream_nodes", lambda *a: ["owned"])
    monkeypatch.setattr(stream_cli, "_stop_owned_processes", lambda p: setattr(state, "cleaned", p))
    monkeypatch.setattr(stream_cli, "rclpy", SimpleNamespace(
        init=lambda: None, ok=lambda: True, shutdown=lambda: None,
    ))
    monkeypatch.setattr(stream_cli, "_summary", lambda _: "sample")
    monkeypatch.setattr(stream_cli, "_stamp", lambda _: "stamp")
    return state


def test_continuous_read_remains_running_after_first_sample_deadline(monkeypatch, read_environment):
    state = read_environment

    class Client:
        def latest(self, *args, **kwargs):
            state.calls += 1
            if state.calls == 3:
                raise KeyboardInterrupt
            return SimpleNamespace(sequence=state.calls, data=None)

        def destroy_node(self):
            state.destroyed = True

    monkeypatch.setattr(stream_cli, "SensorHubClient", Client)
    assert stream_cli.read_stream("depth_image", []) == 0
    assert state.calls == 3  # Calls continue at t=31s and t=62s.
    assert state.destroyed and state.cleaned == ["owned"]


def test_first_sample_timeout_still_fails_and_cleans_up(monkeypatch, read_environment):
    state = read_environment

    class Client:
        def latest(self, *args, **kwargs):
            state.calls += 1
            return None

        def destroy_node(self):
            state.destroyed = True

    monkeypatch.setattr(stream_cli, "SensorHubClient", Client)
    assert stream_cli.read_stream("phone_gps", []) == 2
    assert state.calls == 2
    assert state.destroyed and state.cleaned == ["owned"]


def test_once_returns_after_the_first_sample(monkeypatch, read_environment):
    state = read_environment
    monkeypatch.setattr(stream_cli, "SensorHubClient", lambda: SimpleNamespace(
        latest=lambda *a, **k: SimpleNamespace(sequence=1, data=None),
        destroy_node=lambda: setattr(state, "destroyed", True),
    ))
    assert stream_cli.read_stream("phone_gps", ["--once"]) == 0
    assert state.destroyed and state.cleaned == ["owned"]


def test_partial_spawn_failure_cleans_previously_started_children(monkeypatch):
    owned = SimpleNamespace(pid=123)
    cleaned = []
    monkeypatch.setattr(stream_cli, "_node_names", lambda _: set())
    monkeypatch.setattr(stream_cli, "_service_names", lambda _: set())
    monkeypatch.setattr(stream_cli, "_stop_owned_processes", cleaned.append)
    starts = []
    def spawn(*args, **kwargs):
        starts.append(args)
        if len(starts) == 1:
            return owned
        raise OSError("fake second spawn failed")
    monkeypatch.setattr(stream_cli.subprocess, "Popen", spawn)
    with pytest.raises(OSError, match="second spawn"):
        stream_cli._start_stream_nodes("phone_gps", "ros2")
    assert cleaned == [[owned]]


def test_stuck_owned_child_cleanup_has_bounded_waits(monkeypatch):
    signals, waits = [], []
    monkeypatch.setattr(stream_cli.os, "killpg", lambda pid, signum: signals.append((pid, signum)))
    def wait(timeout):
        waits.append(timeout)
        if len(waits) < 3:
            raise stream_cli.subprocess.TimeoutExpired("fake", timeout)
    process = SimpleNamespace(pid=123, poll=lambda: None, wait=wait)
    stream_cli._stop_owned_processes([process])
    assert waits == [5.0, 5.0, 2.0]
    assert [s for _,s in signals] == [stream_cli.signal.SIGINT, stream_cli.signal.SIGTERM, stream_cli.signal.SIGKILL]


def test_client_constructor_failure_still_reaps_owned_children(monkeypatch, read_environment):
    def fail():
        raise RuntimeError("fake client construction failed")
    monkeypatch.setattr(stream_cli, "SensorHubClient", fail)
    with pytest.raises(RuntimeError, match="construction"):
        stream_cli.read_stream("phone_gps", [])
    assert read_environment.cleaned == ["owned"]


@pytest.mark.parametrize("args", [["--hz", "nan"], ["--timeout", "inf"], ["--max-age", "nan"]])
def test_nonfinite_read_arguments_fail_before_any_startup(monkeypatch, args):
    monkeypatch.setattr(stream_cli, "_start_stream_nodes", lambda *a: pytest.fail("must not spawn"))
    with pytest.raises(SystemExit) as error:
        stream_cli.read_stream("phone_gps", args)
    assert error.value.code == 2
