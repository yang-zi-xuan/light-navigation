import importlib.util
from pathlib import Path
import struct
import threading
from types import SimpleNamespace

import pytest

SOURCE = Path(__file__).resolve().parents[2] / "phone_camera/examples/read_camera.py"
spec = importlib.util.spec_from_file_location("astra_capture_time_test", SOURCE)
camera = importlib.util.module_from_spec(spec)
spec.loader.exec_module(camera)


def test_clock_mapping_uses_android_uptime_and_bounds_query_latency(monkeypatch):
    android = 2000000000
    offset = 1700000000000000000
    wall = iter([offset + android - 6000000, offset + android + 6000000])
    mono = iter([10000000000, 10012000000])
    monkeypatch.setattr(camera.time, "time_ns", lambda: next(wall))
    monkeypatch.setattr(camera.time, "monotonic_ns", lambda: next(mono))
    monkeypatch.setattr(camera.subprocess, "run", lambda *a, **kw: SimpleNamespace(
        stdout="Applications Graphics Acceleration Info:\nUptime: 2000 Realtime: 582432\n"))
    mapped, uncertainty, _, _ = camera.phone_clock_sample("test")
    assert abs(mapped-offset) <= uncertainty
    assert uncertainty == 6500000


def test_mapped_time_rejects_wrong_clock_epoch_and_retains_pts(monkeypatch):
    clk = camera.MediaClock("test", threading.Event())
    wall, mono, pts = 1700000042000000000, 99000000000, 42000000000
    monkeypatch.setattr(camera.time, "time_ns", lambda: wall)
    monkeypatch.setattr(camera.time, "monotonic_ns", lambda: mono)
    assert clk.map(pts, 1)["state"] == "clock_unavailable"
    clk.best = (wall-pts-70000000, 2000000, mono, wall-mono)
    result=clk.map(pts,2)
    assert result["capture_unix_ns"] == wall-70000000
    assert result["uncertainty_ns"] == 3000000
    assert result["device_pts_ns"] == pts and result["sequence"] == 2
    assert clk.map(pts+10000000000, 3)["state"] == "encoder_clock_mismatch"
    clk.best = (0, 1, mono-46000000000, wall-mono)
    assert clk.map(pts, 4)["state"] == "clock_mapping_expired"


def test_gdp_reads_buffer_type_length_and_pts():
    header=bytearray(62)
    header[:2]=b"\x01\x00"
    struct.pack_into(">HIQ",header,4,1,640*360*3,123456789)
    assert camera.gdp_header(header)==(1,640*360*3,123456789)
    with pytest.raises(ValueError):
        camera.gdp_header(header[:-1])
