"""Navigation validation/ADB regression tests; no device or ROS graph access."""
import ast
import copy
import importlib.util
import json
from pathlib import Path
import shlex
from types import SimpleNamespace

import pytest


ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("navigation_reader", ROOT / "phone_gps/read_navigation.py")
reader = importlib.util.module_from_spec(spec)
spec.loader.exec_module(reader)


def snapshot():
    return {
        "schema_version": 1, "source": "amap_web_walking", "session_id": "route-1", "seq": 7,
        "updated_at_unix_ms": 1793431400000, "updated_elapsed_realtime_ms": 100000,
        "state": "navigating", "message": "raw phone errors are not forwarded",
        "location": {"longitude": 116.3, "latitude": 39.9, "coordinate_system": "wgs84",
                     "accuracy_m": 8, "provider": "gps", "age_ms": 300, "is_mock": False},
        "map_location": {"longitude": 116.306, "latitude": 39.906, "coordinate_system": "gcj02", "age_ms": 300},
        "destination": {"longitude": 116.31, "latitude": 39.91, "coordinate_system": "gcj02", "name": "Gate"},
        "navigation": {"instruction": "Turn left", "road": "Road", "action": "left", "assistant_action": "",
                       "step_index": 0, "step_count": 3, "remaining_distance_m": 300,
                       "remaining_duration_s": 240, "distance_to_next_turn_m": 30,
                       "distance_to_destination_m": 200, "off_route_distance_m": 2,
                       "next_waypoint": {"longitude": 116.307, "latitude": 39.907, "coordinate_system": "gcj02"}},
    }


@pytest.mark.parametrize("message, expected", [
    ("偏离路线约 41 米，等待重新规划", {"off_route_distance_m": 41}),
    ("当前位置明显退离路线进度，等待重新规划", {"off_route_reversed": True}),
    ("偏离路线约 41 米，等待重新规划。其他文字", {}),
])
def test_off_route_phone_details_are_measurements_only(message, expected):
    raw = snapshot()
    raw.update(state="off_route", message=message, navigation=None)
    result = reader.sanitize_snapshot(raw, 100)
    assert {k: v for k, v in result.items() if k.startswith("off_route_")} == expected
    assert result["message"] == reader.MESSAGES["off_route"]
    assert result["navigation"] is None and not result["navigable"]


def test_route_entry_is_live_but_does_not_claim_a_road_step():
    raw = snapshot()
    nav = raw["navigation"]
    nav.update(phase="approaching_route", entry_bearing_deg=291.5, entry_distance_m=41,
               instruction="前往步行路线入口", step_index=None, remaining_distance_m=None,
               remaining_duration_s=None, distance_to_next_turn_m=None)
    snapshot_result = reader.sanitize_snapshot(raw, 100)
    assert snapshot_result["navigable"]
    entry = snapshot_result["navigation"]
    assert entry["entry_distance_m"] == 41 and entry["entry_bearing_deg"] == 291.5
    assert entry["step_index"] is None and entry["remaining_distance_m"] is None
    for invalid in ({"entry_bearing_deg": 360}, {"entry_distance_m": -1},
                    {"next_waypoint": None}, {"step_index": 0}):
        raw["navigation"] = dict(nav, **invalid)
        assert not reader.sanitize_snapshot(raw, 100)["navigable"]
    raw["navigation"] = nav
    assert not reader.sanitize_snapshot(raw, 130)["navigable"]


def test_map_point_keeps_its_own_fix_source_and_accuracy():
    raw = snapshot()
    raw.update(state="off_route", navigation=None)
    raw["map_location"].update(provider="network", accuracy_m=37, age_ms=2100)
    raw["location"].update(provider="gps", accuracy_m=8, age_ms=200)
    result = reader.sanitize_snapshot(raw, 100)
    assert result["map_location"]["provider"] == "network"
    assert result["map_location"]["accuracy_m"] == 37
    assert result["location"]["provider"] == "gps"
    assert result["map_location"]["age_ms"] == 2100


def test_rear_camera_compass_ages_independently_of_gps():
    raw = snapshot()
    now = raw["updated_elapsed_realtime_ms"] / 1000
    raw.update(state="waiting_location", location=None, map_location=None, navigation=None,
               compass={"axis": "rear_camera", "heading_deg": 359.0, "reference": "true_north",
                        "accuracy": 2, "sample_elapsed_realtime_ms": now * 1000 - 200})
    result = reader.sanitize_snapshot(raw, now)
    assert not result["navigable"]
    assert result["compass"]["age_seconds"] == pytest.approx(.2)
    assert reader.age_snapshot(result, 3)["compass"]["age_seconds"] == pytest.approx(3.2)
    raw["compass"]["sample_elapsed_realtime_ms"] = (now + 2) * 1000
    assert "compass" not in reader.sanitize_snapshot(raw, now)
    raw["compass"]["sample_elapsed_realtime_ms"] = now * 1000
    raw["compass"]["heading_deg"] = float("nan")
    assert "compass" not in reader.sanitize_snapshot(raw, now)


def test_poll_wakes_ros_publisher_immediately_and_honors_shutdown():
    import threading
    from unittest.mock import Mock
    PhoneNavigationNode = isolated_phone_node("_poll")

    reader = Mock()
    reader.read_navigation.return_value = {"state": "navigating"}
    node = SimpleNamespace(reader=reader, serial=None, max_snapshot_age_seconds=5,
                           max_location_age_seconds=5, max_accuracy_m=50, _lock=threading.Lock(),
                           _stopping=threading.Event(), _inflight=True, _ready=Mock())
    PhoneNavigationNode._poll(node)
    node._ready.trigger.assert_called_once_with()
    assert node._result == reader.read_navigation.return_value
    assert not node._inflight
    node._stopping.set()
    PhoneNavigationNode._poll(node)
    node._ready.trigger.assert_called_once()


def test_live_snapshot_preserves_guidance_and_uses_android_monotonic_clock():
    raw = snapshot()
    raw["updated_at_unix_ms"] = 1  # Host/phone wall-clock differences do not affect freshness.
    result = reader.sanitize_snapshot(raw, 101)
    assert result["ok"] and result["fresh"] and result["navigable"]
    assert result["snapshot_age_seconds"] == 1
    assert result["effective_location_age_seconds"] == pytest.approx(1.3)
    assert result["navigation"]["instruction"] == "Turn left"


@pytest.mark.parametrize("path,value", [
    (("schema_version",), True), (("schema_version",), 2), (("source",), "wrong"),
    (("updated_elapsed_realtime_ms",), 102000), (("seq",), -1),
    (("location", "longitude"), 181), (("location", "latitude"), float("nan")),
    (("location", "accuracy_m"), float("inf")), (("location", "age_ms"), -1),
    (("location", "coordinate_system"), "gcj02"), (("location", "is_mock"), "false"),
    (("map_location", "coordinate_system"), "wgs84"), (("destination", "latitude"), -91),
    (("navigation", "remaining_distance_m"), -1), (("navigation", "remaining_duration_s"), float("inf")),
    (("navigation", "step_index"), 3), (("navigation", "step_count"), 0),
    (("navigation", "next_waypoint", "longitude"), None),
])
def test_invalid_schema_coordinates_and_numbers_never_produce_guidance(path, value):
    raw = snapshot()
    target = raw
    for key in path[:-1]:
        target = target[key]
    target[path[-1]] = value
    result = reader.sanitize_snapshot(raw, 101)
    assert result["status"] == "invalid"
    assert not result["ok"] and not result["navigable"] and result["navigation"] is None


@pytest.mark.parametrize("mutation,uptime,expected", [
    ({}, 106, "stale"), ({"age_ms": 4500}, 101, "stale_location"),
    ({"is_mock": True}, 101, "mock_location"), ({"accuracy_m": 51}, 101, "poor_accuracy"),
])
def test_unusable_position_or_stale_file_never_produces_guidance(mutation, uptime, expected):
    raw = snapshot()
    raw["location"].update(mutation)
    result = reader.sanitize_snapshot(raw, uptime)
    assert result["status"] == expected
    assert not result["navigable"] and result["navigation"] is None


def test_map_conversion_age_is_checked_and_missing_key_is_explicit():
    raw = snapshot()
    raw["map_location"]["age_ms"] = 4500
    assert reader.sanitize_snapshot(raw, 101)["status"] == "stale_location"
    raw.update(state="api_key_missing", location=None, map_location=None, navigation=None)
    result = reader.sanitize_snapshot(raw, 101)
    assert result["status"] == "api_key_missing" and not result["navigable"]


def test_missing_accuracy_preserves_wait_state_and_cannot_enable_navigation():
    raw = snapshot()
    raw["location"]["accuracy_m"] = None
    assert reader.sanitize_snapshot(raw, 101)["status"] == "poor_accuracy"
    raw.update(state="waiting_location", navigation=None)
    result = reader.sanitize_snapshot(raw, 101)
    assert result["status"] == "waiting_location" and result["location"]["accuracy_m"] is None
    assert not result["navigable"]


def test_fresh_arrival_is_a_valid_terminal_state_without_movement_guidance():
    raw = snapshot()
    raw["state"] = "arrived"
    raw["navigation"].update(step_index=2, remaining_distance_m=0, remaining_duration_s=0,
                             distance_to_next_turn_m=0, distance_to_destination_m=0,
                             instruction="Destination reached")
    result = reader.sanitize_snapshot(raw, 101)
    assert result["status"] == "ok" and result["state"] == "arrived" and result["fresh"]
    assert result["ok"] and not result["navigable"]
    assert result["navigation"]["remaining_distance_m"] == 0
    assert result["message"] == "Destination reached"
    raw["location"]["age_ms"] = 4500
    invalid_arrival = reader.sanitize_snapshot(raw, 101)
    assert invalid_arrival["status"] == "stale_location" and not invalid_arrival["ok"]
    assert invalid_arrival["navigation"] is None
    # Arrival must also expire while a subsequent ADB read is still pending.
    expired = reader.age_snapshot(result, 4)
    assert expired["status"] == "stale_location" and not expired["ok"]
    assert expired["navigation"] is None


def test_unknown_fields_and_raw_errors_with_credentials_are_not_returned():
    raw = snapshot()
    secret = "abcdef0123456789abcdef0123456789"
    raw.update(api_key=secret, message="HTTP error https://example.com?key=" + secret, debug={"key": secret}, error_code=secret)
    raw["navigation"]["instruction"] = "Read https://example.com?key=" + secret
    raw["destination"]["name"] = "api_key=" + secret
    rendered = json.dumps(reader.sanitize_snapshot(raw, 101))
    assert secret not in rendered and "example.com" not in rendered
    assert "debug" not in rendered


def test_cache_is_expired_while_adb_reader_is_stuck():
    result = reader.sanitize_snapshot(snapshot(), 101)
    assert reader.age_snapshot(result, 1)["navigable"]
    stale = reader.age_snapshot(result, 5)
    assert stale["status"] == "stale" and not stale["fresh"] and not stale["ok"]
    assert stale["navigation"] is None and result["navigable"]  # Copy, not mutation.


def test_default_read_never_installs_launches_or_controls_app(monkeypatch):
    calls = []
    def run(args, **kwargs):
        calls.append((args, kwargs))
        if args == ["adb", "devices"]:
            return SimpleNamespace(returncode=0, stdout="List of devices attached\nphone1\tdevice\n", stderr="")
        command = args[-1]
        if "navigation.json" in command:
            return SimpleNamespace(returncode=0, stdout=json.dumps(snapshot()), stderr="")
        if "/proc/uptime" in command:
            return SimpleNamespace(returncode=0, stdout="101.0 500.0\n", stderr="")
        pytest.fail("Unexpected device operation: " + repr(args))
    monkeypatch.setattr(reader, "_run", run)
    assert reader.read_navigation()["navigable"]
    rendered = repr(calls)
    assert "am start" not in rendered and "install" not in rendered and "force-stop" not in rendered


def test_disconnect_and_absent_file_have_safe_explicit_states(monkeypatch):
    monkeypatch.setattr(reader, "find_serial", lambda _: "phone1")
    monkeypatch.setattr(reader, "_shell", lambda *args: SimpleNamespace(returncode=1, stdout="", stderr="No such file"))
    assert reader.read_navigation()["status"] == "missing_state"
    def disconnected(_):
        raise reader.NavigationError("disconnected")
    monkeypatch.setattr(reader, "find_serial", disconnected)
    assert reader.read_navigation()["status"] == "disconnected"


def test_configure_key_only_uses_stdin_and_atomic_private_write(tmp_path, monkeypatch):
    secret = "abcdef0123456789abcdef0123456789"
    path = tmp_path / "key.txt"
    path.write_text(secret)
    calls = []
    def run(args, **kwargs):
        calls.append((args, kwargs))
        return SimpleNamespace(returncode=0, stdout="", stderr="")
    monkeypatch.setattr(reader, "_run", run)
    result = reader.configure_key("phone1", path)
    assert secret not in json.dumps(result)
    args, kwargs = calls[0]
    assert secret not in repr(args)
    assert json.loads(kwargs["input_text"])["web_service_api_key"] == secret
    assert "umask 077" in args[-1] and "mv files/amap_config.json.tmp" in args[-1]


def test_web_key_pair_only_uses_stdin_and_never_copies_extra_fields(tmp_path, monkeypatch):
    path = tmp_path / "web-key.json"
    secret = "abcdef0123456789abcdef0123456789"
    path.write_text(json.dumps({"web_api_key": secret, "security_js_code": secret,
                                "debug": "must not copy"}))
    calls = []
    monkeypatch.setattr(reader, "_run", lambda args, **kwargs: calls.append((args, kwargs))
                        or SimpleNamespace(returncode=0, stdout="", stderr=""))
    result = reader.configure_web_key("phone1", path)
    args, kwargs = calls[0]
    assert secret not in repr(args) and secret not in json.dumps(result)
    assert json.loads(kwargs["input_text"]) == {"web_api_key": secret, "security_js_code": secret}
    assert "umask 077" in args[-1] and "mv files/amap_web_config.json.tmp" in args[-1]


@pytest.mark.parametrize("raw", [{"web_api_key": "abcdef0123456789"}, [],
                                  {"web_api_key": True, "security_js_code": "abcdef0123456789"}])
def test_incomplete_web_pair_is_rejected_before_adb(tmp_path, monkeypatch, raw):
    path = tmp_path / "web-key.json"
    path.write_text(json.dumps(raw))
    monkeypatch.setattr(reader, "_run", lambda *a, **kw: pytest.fail("Should not access device"))
    with pytest.raises(ValueError):
        reader.configure_web_key("phone1", path)


def test_explicit_control_quotes_destination_and_never_force_stops(monkeypatch):
    calls = []
    monkeypatch.setattr(reader, "_run", lambda args, **kwargs: calls.append(args) or SimpleNamespace(returncode=0, stdout="", stderr=""))
    name = "gate; touch /tmp/not-executed"
    reader.control_navigation("phone1", "start", longitude=116, latitude=39, name=name)
    command = calls[0][-1]
    parsed = shlex.split(command)
    assert parsed[parsed.index("destination_name") + 1] == name
    assert "force-stop" not in command and "key" not in command


def test_history_metadata_is_compact_and_invalid_identifiers_are_dropped():
    raw = snapshot()
    raw.update(route_id="saved_1", route_version="a" * 64, route_saved=True,
               route_name="Gate", planning_waypoint_count=2, routes=[{"private": "history"}])
    result = reader.sanitize_snapshot(raw, 101)
    assert result["route_id"] == "saved_1" and result["route_version"] == "a" * 64
    assert result["route_saved"] is True and result["planning_waypoint_count"] == 2
    assert "routes" not in result
    raw.update(route_id="../amap_config", route_version="bad", planning_waypoint_count=9)
    result = reader.sanitize_snapshot(raw, 101)
    assert not {"route_id", "route_version", "planning_waypoint_count"}.intersection(result)


def test_waypoints_are_validated_before_navigation_intent(monkeypatch):
    calls = []
    monkeypatch.setattr(reader, "_shell", lambda *a, **kw: calls.append(a) or SimpleNamespace(returncode=0, stdout="", stderr=""))
    reader.control_navigation("phone1", "start", longitude=116, latitude=39, waypoints="[[116.1,39.1]]")
    args = calls[0][1]
    assert json.loads(args[args.index("waypoints_json") + 1]) == [[116.1, 39.1]]
    for invalid in ([[]], [[181, 39]], [[True, 39]], [[116, 39]] * 9):
        before = len(calls)
        with pytest.raises(ValueError):
            reader.control_navigation("phone1", "start", longitude=116, latitude=39, waypoints=invalid)
        assert len(calls) == before


def test_list_and_export_are_read_only_and_cannot_read_other_private_files(monkeypatch):
    calls = []
    def shell(serial, args, **kwargs):
        calls.append(args)
        return SimpleNamespace(returncode=1, stdout="", stderr="No such file")
    monkeypatch.setattr(reader, "_shell", shell)
    assert reader.list_routes("phone1")["routes"] == []
    assert calls == [["run-as", reader.PACKAGE, "cat", "files/route_index.json"]]
    for invalid in ("../amap_config", "x/y", "", "x;echo injected"):
        with pytest.raises(ValueError):
            reader.export_route("phone1", invalid)
    assert len(calls) == 1


def test_import_uses_stdin_and_waits_for_the_matching_action_receipt(tmp_path, monkeypatch):
    path = tmp_path / "route.json"
    path.write_text(json.dumps({"walking": {"path": [[116, 39], [116.1, 39.1]]}}))
    calls = []
    request = "f" * 32
    monkeypatch.setattr(reader.uuid, "uuid4", lambda: SimpleNamespace(hex=request))
    def shell(serial, args, **kwargs):
        calls.append((args, kwargs))
        if args[-1] == "files/route_action_result.json":
            return SimpleNamespace(returncode=0, stdout=json.dumps({"request_id": request, "action": "import", "ok": True, "route_id": "r1"}), stderr="")
        return SimpleNamespace(returncode=0, stdout="", stderr="")
    monkeypatch.setattr(reader, "_shell", shell)
    result = reader.route_action("phone1", "import", import_file=path)
    assert result["ok"] and result["route_id"] == "r1"
    assert json.loads(calls[0][1]["input_text"])["_import_request_id"] == request
    assert "walking" not in repr(calls[0][0])
    assert calls[1][0][calls[1][0].index("route_request_id") + 1] == request


def test_phone_rejection_is_not_reported_as_success_or_raw_error(monkeypatch):
    request = "f" * 32
    monkeypatch.setattr(reader.uuid, "uuid4", lambda: SimpleNamespace(hex=request))
    def shell(serial, args, **kwargs):
        raw = {"request_id": request, "action": "load", "ok": False, "error": "secret arbitrary error"}
        return SimpleNamespace(returncode=0, stdout=json.dumps(raw) if args[-1].endswith(".json") else "", stderr="")
    monkeypatch.setattr(reader, "_shell", shell)
    result = reader.route_action("phone1", "load", route_id="missing")
    assert result["ok"] is False and "secret" not in json.dumps(result)


def test_launch_navigation_is_optional_without_adding_a_buffer_stream():
    import yaml
    from sensor_hub.config import active_streams, validate_config
    config = yaml.safe_load((ROOT / "sensor_hub/config/sensors.yaml").read_text(encoding="utf-8"))
    assert config["phone_navigation"]["enabled"] is True
    assert "phone_navigation" not in active_streams(config)
    for invalid in ["false", None]:
        broken = copy.deepcopy(config)
        broken["phone_navigation"]["enabled"] = invalid
        with pytest.raises(ValueError):
            validate_config(broken)


@pytest.mark.parametrize("navigation_enabled,phone_enabled,expected", [(True, True, True), (False, True, False), (True, False, False)])
def test_launch_switches_and_optional_exit_do_not_stop_other_sensors(tmp_path, navigation_enabled, phone_enabled, expected):
    import os
    import yaml
    from sensor_hub.config import active_streams, validate_config
    config = yaml.safe_load((ROOT / "sensor_hub/config/sensors.yaml").read_text(encoding="utf-8"))
    config["phone_navigation"]["enabled"] = navigation_enabled
    config["drivers"]["phone"]["enabled"] = phone_enabled
    path = tmp_path / "sensors.yaml"
    path.write_text(yaml.safe_dump(config))
    source = ROOT / "sensor_hub/launch/sensor_hub.launch.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "_load_config"]
    env = dict(os=os, shlex=shlex, yaml=yaml, validate_config=validate_config, active_streams=active_streams,
               get_package_share_directory=lambda _: str(tmp_path),
               LaunchConfiguration=lambda _: SimpleNamespace(perform=lambda context: str(path)),
               LogInfo=lambda **kwargs: ("log", kwargs),
               Node=lambda **kwargs: SimpleNamespace(kind="node", **kwargs),
               ExecuteProcess=lambda **kwargs: SimpleNamespace(kind="process", **kwargs),
               RegisterEventHandler=lambda handler: ("event", handler),
               OnProcessExit=lambda **kwargs: kwargs, Shutdown=lambda **kwargs: ("shutdown", kwargs))
    exec(compile(tree, str(source), "exec"), env)
    actions = env["_load_config"](None)
    navigation = [a for a in actions if getattr(a, "name", None) == "phone_navigation_node"]
    assert bool(navigation) is expected
    if navigation:
        assert navigation[0].respawn is True
        # Optional navigation exits have no whole-launch Shutdown handler.
        assert not any(isinstance(a, tuple) and a[0] == "event" and a[1]["target_action"] is navigation[0]
                       for a in actions)


def isolated_phone_node(method_name):
    source = ROOT / "sensor_hub/sensor_hub/phone_navigation_node.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef))
    cls.body = [method for method in cls.body if isinstance(method, ast.FunctionDef) and method.name == method_name]
    tree.body = [cls]
    env = {"Node": object, "time": SimpleNamespace(monotonic=lambda: 110.0), "json": json,
           "String": lambda **kwargs: kwargs}
    exec(compile(tree, str(source), "exec"), env)
    return env["PhoneNavigationNode"]


def test_ros_publish_expiry_without_starting_ros_or_adb():
    import threading
    sent = []
    node = SimpleNamespace(_lock=threading.Lock(), _inflight=True, _stopping=threading.Event(),
                           _result=reader.sanitize_snapshot(snapshot(), 101), _received_monotonic=100,
                           _next_poll=0, reader=reader, max_snapshot_age_seconds=5,
                           max_location_age_seconds=5, publisher=SimpleNamespace(publish=sent.append),
                           status_publisher=SimpleNamespace(publish=sent.append))
    isolated_phone_node("_publish_snapshot")._publish_snapshot(node)
    data, status = [json.loads(message["data"]) for message in sent]
    assert data["status"] == status["status"] == "stale"
    assert data["navigation"] is None and not data["navigable"]


def test_lightnav_phone_app_selection(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    apps = reader.navigation_app
    assert apps.selected() == apps.ORIGINAL
    assert apps.activity(apps.ORIGINAL) == "org.robotworkspace.phonegps/.NavigationActivity"
    path = tmp_path / "astra" / "lightnav-phone-app"
    path.parent.mkdir()
    path.write_text(apps.LIGHTNAV, encoding="ascii")
    assert apps.selected() == apps.LIGHTNAV
    assert apps.activity(apps.selected()) == apps.LIGHTNAV + "/org.robotworkspace.phonegps.NavigationActivity"
    path.write_text("unknown.package", encoding="ascii")
    with pytest.raises(ValueError):
        apps.selected()

def test_adjacent_road_exit_is_separate_from_the_following_turn():
    raw = snapshot()
    raw["navigation"].update(instruction="向东步行43米左转", action="左转", distance_to_next_turn_m=0,
                             next_step_index=1, next_step_instruction="沿詹天佑路步行52米右转", next_step_bearing_deg=0)
    result = reader.sanitize_snapshot(raw, 100)["navigation"]
    assert result["action"] == "左转"
    assert (result["next_step_index"], result["next_step_instruction"], result["next_step_bearing_deg"]) == (
        1, "沿詹天佑路步行52米右转", 0)
    raw["navigation"]["next_step_bearing_deg"] = 360
    assert "next_step_bearing_deg" not in reader.sanitize_snapshot(raw, 100)["navigation"]
    for invalid in (0, 2, True, None):
        raw["navigation"]["next_step_index"] = invalid
        result = reader.sanitize_snapshot(raw, 100)["navigation"]
        assert "next_step_bearing_deg" not in result and "next_step_instruction" not in result
        assert result["instruction"] == "向东步行43米左转"
