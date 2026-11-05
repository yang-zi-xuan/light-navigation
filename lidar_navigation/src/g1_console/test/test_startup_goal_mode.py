"""Check CLI read-only override before any ROS initialization or server start."""
from pathlib import Path
import pytest
from g1_console import server
from g1_console.configuration import load_profile


class BeforeRosInitialization(Exception):
    pass


@pytest.mark.parametrize("flag,initial,expected", [
    ("--disable-goals", True, False),
    ("--enable-goals", False, True),
])
def test_cli_goal_mode_overrides_profile_before_ros(monkeypatch, flag, initial, expected):
    profile = {"goals": {"enabled": initial}, "allowed_hosts": []}
    monkeypatch.setattr(server, "get_package_share_directory", lambda name: "/unused")
    monkeypatch.setattr(server, "load_profile", lambda path: profile)
    def stop_before_ros(**kwargs):
        raise BeforeRosInitialization()
    monkeypatch.setattr(server.rclpy, "init", stop_before_ros)
    with pytest.raises(BeforeRosInitialization):
        server.main([flag])
    assert profile["goals"]["enabled"] is expected


def test_default_profile_is_read_only():
    profile = load_profile(Path(__file__).parents[1] / "config/observe.yaml")
    assert profile["goals"]["enabled"] is False
