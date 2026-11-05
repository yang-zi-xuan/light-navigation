"""Phone map observations are read-only and preserve the picture's own context."""
import base64
import copy
import json
import struct
from types import SimpleNamespace
import zlib

import pytest

from test_phone_navigation import reader, snapshot


def image_bytes(width=1, height=1):
    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress((b"\0" + b"\x20\x40\x60" * width) * height)) + chunk(b"IEND", b""))


def map_snapshot():
    navigation = snapshot()
    navigation.update(map_view_ready=True, map_view_visible=True, target_request_id="target-1",
                      map_view_generation=1, map_route_generation=2)
    raw = {"schema_version": 1, "source": "phone_navigation_map", "map_ready": True,
           "coordinate_system": "gcj02", "reference_only": True, "captured_elapsed_realtime_ms": 100200,
           "width": 1, "height": 1, "mime_type": "image/png", "navigation_snapshot": navigation,
           "png_base64": base64.b64encode(image_bytes()).decode("ascii")}
    current = copy.deepcopy(navigation)
    current["seq"] += 1
    current["updated_elapsed_realtime_ms"] += 500
    return raw, current


def test_map_retains_exact_png_and_original_sequence_without_exposing_private_fields():
    raw, current = map_snapshot()
    raw["private"] = "secret-data"
    raw["navigation_snapshot"]["security_js_code"] = "secret-data"
    result = reader.sanitize_navigation_map(raw, current, 101)
    assert result["ok"] and result["fresh"] and result["map_ready"]
    assert result["reference_only"] and result["navigable"]
    assert result["seq"] == raw["navigation_snapshot"]["seq"] < current["seq"]
    assert result["age_ms"] == pytest.approx(800)
    assert base64.b64decode(result["png_base64"]) == image_bytes()
    assert "secret-data" not in json.dumps(result)


@pytest.mark.parametrize("field", ["session_id", "target_request_id", "route_id", "route_version", "state"])
def test_changed_navigation_identity_never_returns_old_map(field):
    raw, current = map_snapshot()
    current[field] = "changed"
    result = reader.sanitize_navigation_map(raw, current, 101)
    assert result["status"] == "map_context_changed"
    assert not result["ok"] and "png_base64" not in result


@pytest.mark.parametrize("field", ["map_view_generation", "map_route_generation"])
def test_config_or_route_replacement_invalidates_old_image_even_with_same_request_id(field):
    raw, current = map_snapshot()
    current[field] += 1
    assert reader.sanitize_navigation_map(raw, current, 101)["status"] == "map_context_changed"


@pytest.mark.parametrize("mutation,status", [
    ({"map_view_ready": False}, "map_not_ready"),
    ({"map_view_visible": False}, "map_not_visible"),
    ({"seq": 0}, "map_context_changed"),
    ({"updated_elapsed_realtime_ms": 90000}, "map_stale"),
])
def test_current_map_availability_and_navigation_age_are_checked(mutation, status):
    raw, current = map_snapshot()
    current.update(mutation)
    result = reader.sanitize_navigation_map(raw, current, 101)
    assert result["status"] == status
    assert "png_base64" not in result


@pytest.mark.parametrize("uptime", [99, 106])
def test_future_or_stale_capture_returns_no_image(uptime):
    result = reader.sanitize_navigation_map(*map_snapshot(), uptime)
    assert not result["fresh"] and "png_base64" not in result


@pytest.mark.parametrize("mutation", [
    {"width": 2}, {"width": True}, {"height": 961}, {"png_base64": "garbage"},
    {"schema_version": True}, {"mime_type": "image/jpeg"}, {"reference_only": False},
])
def test_invalid_image_envelope_never_reaches_model(mutation):
    raw, current = map_snapshot()
    raw.update(mutation)
    result = reader.sanitize_navigation_map(raw, current, 101)
    assert result["status"] == "map_invalid" and "png_base64" not in result


def test_map_can_be_visual_reference_without_claiming_gps_guidance():
    raw, current = map_snapshot()
    for navigation in (raw["navigation_snapshot"], current):
        navigation.update(state="idle", navigation=None, location=None, map_location=None)
    result = reader.sanitize_navigation_map(raw, current, 101)
    assert result["ok"] and result["reference_only"]
    assert not result["navigable"] and not result["navigation_ok"]
    assert result["navigation"] is None


@pytest.mark.parametrize("old_map", [None, {}, {"png_base64": "broken previous map"}])
def test_unsupported_android_version_returns_explicit_status_before_old_image_validation(old_map):
    _, current = map_snapshot()
    current["map_capture_supported"] = False
    result = reader.sanitize_navigation_map(old_map, current, 101)
    assert result["status"] == "map_capture_unsupported"
    assert not result["ok"] and "png_base64" not in result


def test_adb_reader_only_reads_private_map_current_state_and_uptime(monkeypatch):
    calls = []
    raw, current = map_snapshot()
    monkeypatch.setattr(reader, "find_serial", lambda requested: "test-device")
    def shell(serial, arguments):
        calls.append(arguments)
        if arguments == ["cat", "/proc/uptime"]:
            return SimpleNamespace(returncode=0, stdout="101.0 5.0", stderr="")
        return SimpleNamespace(returncode=0, stdout=json.dumps({"map": raw, "current": current}), stderr="")
    monkeypatch.setattr(reader, "_shell", shell)
    result = reader.read_navigation_map()
    assert result["ok"]
    assert len(calls) == 2
    assert calls[0][:4] == ["run-as", reader.PACKAGE, "sh", "-c"]
    assert "navigation_map.json" in calls[0][4]
    assert not any(token in str(calls) for token in ("am start", "screencap", "install"))


def test_map_cli_prints_one_json_and_does_not_control_navigation(monkeypatch, capsys):
    result = reader.sanitize_navigation_map(*map_snapshot(), 101)
    monkeypatch.setattr(reader, "read_navigation_map", lambda *args, **kwargs: result)
    monkeypatch.setattr(reader, "control_navigation", lambda *args, **kwargs: pytest.fail("must not control app"))
    assert reader.main(["--map"]) == 0
    assert json.loads(capsys.readouterr().out) == result
    with pytest.raises(SystemExit):
        reader.main(["--map", "--action", "open"])


def test_screen_accepts_navigation_panel_size_and_preserves_original_context():
    raw, current = map_snapshot()
    raw.update(source="phone_navigation_screen", width=1920, height=1000,
               png_base64=base64.b64encode(image_bytes(1920, 1000)).decode("ascii"))
    result = reader.sanitize_navigation_map(raw, current, 101, view="screen")
    assert result["ok"] and result["source"] == "phone_navigation_screen"
    assert result["width"] == 1920 and result["height"] == 1000
    assert result["seq"] == raw["navigation_snapshot"]["seq"]
    assert result["navigation"]["instruction"] == "Turn left"
    # A screen image cannot masquerade as the small map-only observation.
    assert not reader.sanitize_navigation_map(raw, current, 101)["ok"]


@pytest.mark.parametrize("width,height", [(1921, 100), (1920, 1080)])
def test_screen_enforces_both_long_edge_and_pixel_budget(width, height):
    raw, current = map_snapshot()
    raw.update(source="phone_navigation_screen", width=width, height=height,
               png_base64=base64.b64encode(image_bytes(width, height)).decode("ascii"))
    result = reader.sanitize_navigation_map(raw, current, 101, view="screen")
    assert result["status"] == "map_invalid" and "png_base64" not in result


@pytest.mark.parametrize("mutation,uptime,status", [
    ({"map_view_visible": False}, 101, "map_not_visible"),
    ({"target_request_id": "new-target"}, 101, "map_context_changed"),
    ({"map_capture_supported": False}, 101, "map_capture_unsupported"),
    ({}, 106, "map_stale"),
])
def test_screen_rejects_settings_page_changed_target_unsupported_and_stale(mutation, uptime, status):
    raw, current = map_snapshot()
    raw["source"] = "phone_navigation_screen"
    current.update(mutation)
    result = reader.sanitize_navigation_map(raw, current, uptime, view="screen")
    assert result["status"] == status and result["source"] == "phone_navigation_screen"
    assert not result["ok"] and "png_base64" not in result


def test_screen_reader_uses_screen_file_and_only_reads_phone(monkeypatch):
    calls = []
    raw, current = map_snapshot()
    raw["source"] = "phone_navigation_screen"
    monkeypatch.setattr(reader, "find_serial", lambda requested: "test-device")
    def shell(serial, arguments):
        calls.append(arguments)
        return SimpleNamespace(returncode=0, stderr="", stdout=("101.0 5.0" if arguments == ["cat", "/proc/uptime"]
                               else json.dumps({"map": raw, "current": current})))
    monkeypatch.setattr(reader, "_shell", shell)
    assert reader.read_navigation_screen()["ok"]
    assert "navigation_screen.json" in calls[0][4] and "navigation_map.json" not in calls[0][4]
    assert not any(token in str(calls) for token in ("am start", "screencap", "install"))


def test_screen_cli_is_single_read_only_observation(monkeypatch, capsys):
    raw, current = map_snapshot()
    raw["source"] = "phone_navigation_screen"
    result = reader.sanitize_navigation_map(raw, current, 101, view="screen")
    monkeypatch.setattr(reader, "read_navigation_screen", lambda *args, **kwargs: result)
    monkeypatch.setattr(reader, "control_navigation", lambda *args, **kwargs: pytest.fail("must not control app"))
    assert reader.main(["--screen"]) == 0
    assert json.loads(capsys.readouterr().out) == result
    for arguments in (["--screen", "--map"], ["--screen", "--action", "open"]):
        with pytest.raises(SystemExit):
            reader.main(arguments)
