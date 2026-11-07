"""Offline validation across Android snapshot, ADB reader, ROS cache and MCP."""
import ast
import copy
import importlib.util
import json
from pathlib import Path
import sys
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agent_harness import coarse_location as coarse
from agent_harness.phone_navigation import navigation_record_from_message, navigation_observation


SOURCE = Path(__file__).resolve().parents[2]
SENSOR = SOURCE / "sensor/phone_gps"
if not SENSOR.is_dir():
    SENSOR = SOURCE / "zixuan.yang-dev/phone_gps"
VLN = Path(__file__).resolve().parents[1]


def fixture():
    return {"schema_version": 1, "source": "phone_coarse_location", "enabled": True,
            "provider_id": "system", "state": "ready", "seq": 1, "updated_at_unix_ms": 1,
            "updated_elapsed_realtime_ms": 100000, "reference_only": True, "navigable": True,
            "usable_for_visual_context": True,
            "location": {"longitude": 116.3, "latitude": 39.9, "coordinate_system": "wgs84",
                         "provider": "network", "accuracy_m": 40, "age_ms": 1000,
                         "is_mock": False, "fix_elapsed_realtime_ms": 99000},
            "map_location": {"longitude": 116.306, "latitude": 39.906, "coordinate_system": "gcj02",
                             "age_ms": 1000, "source_fix_elapsed_realtime_ms": 99000},
            "target": {"longitude": 116.32, "latitude": 39.906, "coordinate_system": "gcj02", "name": "Gate"},
            "target_reference": {"distance_m": 1, "geographic_bearing_deg": 270, "geographic_direction": "W"},
            "limits": {"max_location_age_ms": 30000, "max_accuracy_m": 200, "bearing_min_distance_accuracy_ratio": 3}}


def sensor_reader():
    spec = importlib.util.spec_from_file_location("coarse_test_reader", SENSOR / "read_navigation.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def nav(raw_coarse):
    return {"schema_version": 1, "source": "amap_web_walking", "state": "api_key_missing",
            "session_id": "idle", "seq": 1, "updated_at_unix_ms": 1,
            "updated_elapsed_realtime_ms": 100000, "location": None, "map_location": None,
            "destination": None, "navigation": None, "coarse_location": raw_coarse}


class CoarsePolicyTests(unittest.TestCase):
    def test_independent_of_navigation_key_and_gps(self):
        reader = sensor_reader()
        frame = reader.sanitize_snapshot(nav(fixture()), 101)
        self.assertFalse(frame["ok"] or frame["navigable"])
        self.assertIsNone(frame["navigation"])
        self.assertTrue(frame["coarse_location"]["usable_for_visual_context"])
        record = navigation_record_from_message(SimpleNamespace(data=json.dumps(frame)), "/nav")
        observed = navigation_observation(record, "/nav")
        result = coarse.observation_from_navigation(observed)
        self.assertTrue(result["ok"] and result["reference_only"])
        self.assertFalse(result["navigable"])
        self.assertIsNone(result["navigation"])
        self.assertEqual(result["target_reference"]["geographic_direction"], "E")
        self.assertGreater(result["target_reference"]["distance_m"], 1000)

    def test_bad_strict_navigation_schema_does_not_discard_valid_coarse(self):
        reader = sensor_reader()
        payload = nav(fixture())
        payload["schema_version"] = 999
        frame = reader.sanitize_snapshot(payload, 101)
        self.assertEqual(frame["status"], "invalid")
        self.assertTrue(frame["coarse_location"]["ok"])
        # Even a malformed strict envelope must not discard separate validated context.
        record = navigation_record_from_message(SimpleNamespace(data=json.dumps({**frame, "schema_version": 999})), "/nav")
        self.assertTrue(navigation_observation(record, "/nav")["coarse_location"]["ok"])

    def test_strict_expiry_is_five_seconds_and_coarse_remains_independent(self):
        reader = sensor_reader()
        frame = reader.sanitize_snapshot(nav(fixture()), 101)
        result = reader.age_snapshot(frame, 6)
        self.assertFalse(result["ok"])
        self.assertTrue(result["coarse_location"]["ok"])
        self.assertAlmostEqual(result["coarse_location"]["effective_location_age_seconds"], 8)
        self.assertFalse(reader.age_snapshot(frame, 29)["coarse_location"]["ok"])

    def test_queue_and_cache_ages_accumulate_exactly_once(self):
        with patch.object(coarse.time, "monotonic_ns", return_value=100_000_000_000):
            initial = coarse.sanitize_snapshot(fixture(), 101)
        with patch.object(coarse.time, "monotonic_ns", return_value=103_000_000_000):
            received = coarse.sanitize_snapshot(initial)
        self.assertEqual(received["effective_location_age_seconds"], 5)
        with patch.object(coarse.time, "monotonic_ns", return_value=107_000_000_000):
            cached = coarse.age_snapshot(received, 4)
        self.assertEqual(cached["effective_location_age_seconds"], 9)
        self.assertEqual(cached["snapshot_age_seconds"], 8)
        self.assertFalse(coarse.age_snapshot(cached, 22)["ok"])

    def test_future_or_malformed_host_clock_is_rejected(self):
        initial = coarse.sanitize_snapshot(fixture(), 101)
        for value in [time.monotonic_ns() + 10_000_000_000, float("nan"), "123", True]:
            with self.subTest(value=value):
                payload = copy.deepcopy(initial)
                payload["host_age_reference_monotonic_ns"] = value
                self.assertEqual(coarse.sanitize_snapshot(payload)["status"], "invalid")

    def test_conversion_identity_mismatch_preserves_only_raw_context(self):
        for field, value in [("source_fix_elapsed_realtime_ms", 98000), ("age_ms", 2000),
                             ("coordinate_system", "wgs84"), ("longitude", float("nan"))]:
            raw = fixture()
            raw["map_location"][field] = value
            result = coarse.sanitize_snapshot(raw, 101)
            self.assertTrue(result["ok"])
            self.assertEqual(result["status"], "bad_conversion")
            self.assertIsNone(result["map_location"])
            self.assertIsNone(result["target_reference"])
            self.assertIsNotNone(result["location"])

    def test_pending_conversion_and_missing_target_still_allow_raw_reference(self):
        raw = fixture()
        raw["map_location"] = None
        result = coarse.sanitize_snapshot(raw, 101)
        self.assertTrue(result["usable_for_visual_context"])
        self.assertIsNone(result["target_reference"])
        raw = fixture()
        raw["target"] = None
        self.assertTrue(coarse.sanitize_snapshot(raw, 101)["ok"])

    def test_unreliable_bearing_has_no_numeric_direction(self):
        raw = fixture()
        raw["target"].update(longitude=116.306001, latitude=39.906)
        reference = coarse.sanitize_snapshot(raw, 101)["target_reference"]
        self.assertFalse(reference["bearing_reliable"])
        self.assertIsNone(reference["geographic_bearing_deg"])
        self.assertIsNone(reference["geographic_direction"])
        self.assertEqual(reference["reason"], "target_too_close_for_accuracy")
        self.assertLess(reference["distance_m"], 1)

    def test_mock_stale_inaccurate_wrong_source_and_nonfinite_are_disabled(self):
        mutations = [("is_mock", True), ("accuracy_m", 201), ("accuracy_m", float("nan")),
                     ("provider", "ip"), ("fix_elapsed_realtime_ms", 98000), ("longitude", 181)]
        for field, value in mutations:
            raw = fixture()
            raw["location"][field] = value
            raw["limits"].update(max_accuracy_m=1e9, max_location_age_ms=1e9)
            result = coarse.sanitize_snapshot(raw, 101)
            self.assertFalse(result["usable_for_visual_context"], field)
            self.assertIsNone(result["location"])
        self.assertFalse(coarse.sanitize_snapshot(fixture(), 131)["ok"])

    def test_provider_registry_is_explicit_and_does_not_import_code(self):
        raw = fixture()
        raw["provider_id"] = "lab_source"
        raw["location"]["provider"] = "lab_fix"
        self.assertEqual(coarse.sanitize_snapshot(raw, 101)["state"], "unsupported_provider")
        coarse.register_provider("lab_source", {"lab_fix"})
        try:
            self.assertTrue(coarse.sanitize_snapshot(raw, 101)["ok"])
        finally:
            coarse.PROVIDERS.pop("lab_source")
        with self.assertRaises(ValueError):
            coarse.register_provider("../../module", {"gps"})

    def test_disabled_snapshot_and_consumer_switch(self):
        raw = fixture()
        raw["enabled"] = False
        self.assertEqual(coarse.sanitize_snapshot(raw, 101)["state"], "disabled")
        self.assertEqual(coarse.sanitize_snapshot(fixture(), 101, enabled=False)["state"], "disabled")
        frame = {"coarse_location": coarse.sanitize_snapshot(fixture(), 101)}
        self.assertEqual(coarse.observation_from_navigation(frame, enabled=False)["state"], "disabled")

    def test_producer_reference_credentials_and_heading_are_never_trusted(self):
        raw = fixture()
        raw.update(key="should-not-appear", heading=123, motor={"forward": 1}, url="https://evil.example/?key=secret")
        raw["target"]["name"] = "Gate https://evil.example/?key=secret"
        raw["target_reference"]["geographic_direction"] = "W"
        value = coarse.sanitize_snapshot(raw, 101)
        rendered = json.dumps(value, allow_nan=False)
        self.assertNotIn("should-not-appear", rendered)
        self.assertNotIn("evil.example", rendered)
        self.assertNotIn("heading", value)
        self.assertEqual(value["target_reference"]["geographic_direction"], "E")

    def test_sensor_and_vln_share_identical_core(self):
        self.assertEqual((SENSOR / "coarse_location.py").read_bytes(),
                         (VLN / "agent_harness/coarse_location.py").read_bytes())


class CoarseControlsTests(unittest.TestCase):
    def test_configuration_is_explicit_atomic_and_preserves_other_settings(self):
        reader = sensor_reader()
        calls = []
        def shell(serial, args, **kwargs):
            calls.append((args, kwargs))
            if args[-1] == "files/coarse_location_config.json":
                return SimpleNamespace(returncode=0, stdout=json.dumps({"enabled": False, "provider": "system", "max_accuracy_m": 80}), stderr="")
            return SimpleNamespace(returncode=0, stdout="", stderr="")
        with patch.object(reader, "_shell", shell):
            reader.configure_coarse_location("phone", enabled=True)
        written = json.loads(calls[1][1]["input_text"])
        self.assertTrue(written["enabled"])
        self.assertEqual(written["max_accuracy_m"], 80)
        self.assertIn("mv files/coarse_location_config.json.tmp", calls[1][0][-1])
        self.assertEqual(calls[2][0][-2:], ["coarse_action", "reload"])
        self.assertNotIn("navigation_action", repr(calls))

    def test_mcp_module_toggle_and_read_only_bridge_command(self):
        from agent_harness.legacy_api_contract import tool_description
        source = VLN / "agent_harness/mcp_server.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        tree.body = [node for node in tree.body if isinstance(node, ast.AsyncFunctionDef) and node.name in {"list_tools", "call_tool", "_dispatch_tool"}]
        calls = []
        frame = {"ok": False, "coarse_location": coarse.sanitize_snapshot(fixture(), 101)}
        async def phone_context():
            calls.append("phone_navigation")
            return frame
        env = dict(tool_description=tool_description, os=SimpleNamespace(getenv=lambda key: None),
                   ListToolsResult=lambda **kwargs: SimpleNamespace(**kwargs), Tool=lambda **kwargs: SimpleNamespace(**kwargs),
                   CallToolResult=lambda **kwargs: SimpleNamespace(**kwargs), TextContent=lambda **kwargs: SimpleNamespace(**kwargs),
                   cfg=SimpleNamespace(phone_coarse_location_enabled=True, phone_navigation_target_enabled=False), coarse_location=coarse, time=time, json=json,
                   _bridge_request=lambda command: calls.append(command) or frame, _phone_context=phone_context)
        exec(compile(tree, str(source), "exec"), env)
        import asyncio
        names = {tool.name for tool in asyncio.run(env["list_tools"](None, None)).tools}
        self.assertIn("observe_phone_coarse_location", names)
        result = asyncio.run(env["call_tool"](None, SimpleNamespace(name="observe_phone_coarse_location", arguments={})))
        self.assertEqual(calls, ["phone_navigation"])
        self.assertTrue(json.loads(result.content[0].text)["ok"])
        env["cfg"].phone_coarse_location_enabled = False
        names = {tool.name for tool in asyncio.run(env["list_tools"](None, None)).tools}
        self.assertNotIn("observe_phone_coarse_location", names)
        self.assertIn("observe_phone_navigation", names)
        calls.clear()
        result = asyncio.run(env["call_tool"](None, SimpleNamespace(name="observe_phone_coarse_location", arguments={})))
        self.assertEqual(calls, [])
        self.assertEqual(json.loads(result.content[0].text)["state"], "disabled")


if __name__ == "__main__":
    unittest.main()
