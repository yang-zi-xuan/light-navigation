"""Deployment paths must not silently fall back to another checkout."""
from pathlib import Path

import pytest

from sensor_hub.config import repo_root


def test_root_is_this_checkout_even_when_cwd_is_another_sensor_project(monkeypatch, tmp_path):
    (tmp_path / "phone_camera").mkdir()
    (tmp_path / "phone_gps").mkdir()
    monkeypatch.chdir(tmp_path)
    monkeypatch.delenv("SENSOR_HUB_REPO_ROOT", raising=False)
    assert repo_root() == Path(__file__).resolve().parents[2]


def test_invalid_explicit_root_fails_instead_of_using_old_robot_project(monkeypatch, tmp_path):
    monkeypatch.setenv("SENSOR_HUB_REPO_ROOT", str(tmp_path))
    with pytest.raises(FileNotFoundError, match="SENSOR_HUB_REPO_ROOT"):
        repo_root()


def test_explicit_valid_root_is_used(monkeypatch, tmp_path):
    (tmp_path / "phone_camera").mkdir()
    (tmp_path / "phone_gps").mkdir()
    monkeypatch.setenv("SENSOR_HUB_REPO_ROOT", str(tmp_path))
    assert repo_root() == tmp_path
