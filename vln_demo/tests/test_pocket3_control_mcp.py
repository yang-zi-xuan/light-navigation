"""MCP-facing camera-control tests; bridge requests are intercepted before ROS."""
import ast
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import runpy
import unittest
import uuid
from types import SimpleNamespace
from unittest.mock import patch

from agent_harness import mcp_server
from agent_harness.autonomous_prompt import NAV_INSTRUCTIONS
from agent_harness.config import Settings


class Pocket3ControlMcpTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        phone = patch.object(mcp_server, "_phone_context", return_value={})
        phone.start()
        self.addCleanup(phone.stop)

    async def call(self, name, arguments=None):
        return await mcp_server.call_tool(None, SimpleNamespace(name=name, arguments=arguments))

    def text(self, result):
        self.assertEqual([part.type for part in result.content], ["text"])
        return json.loads(result.content[0].text)

    async def test_state_and_control_tools_are_discoverable_with_precise_schemas(self):
        tools = (await mcp_server.list_tools(None, None)).tools
        by_name = {tool.name: tool for tool in tools}
        self.assertEqual(len(by_name), len(tools))
        self.assertTrue({"observe_pocket3_state", "set_pocket3_control", "observe_pocket3_image",
                         "observe_pocket3_image_hd", "observe_phone_image", "observe_phone_image_hd"} <= set(by_name))
        state = by_name["observe_pocket3_state"].model_dump(by_alias=True)["inputSchema"]
        self.assertEqual(state["properties"], {})
        self.assertFalse(state["additionalProperties"])
        schema = by_name["set_pocket3_control"].model_dump(by_alias=True)["inputSchema"]
        self.assertEqual(set(schema["required"]), {"control", "value"})
        self.assertFalse(schema["additionalProperties"])
        self.assertEqual(set(schema["properties"]), {"control", "value"})
        self.assertEqual(set(schema["properties"]["control"]["enum"]),
                         {"pan_deg", "tilt_deg", "zoom_raw", "zoom_ratio"})
        self.assertEqual(schema["properties"]["value"]["type"], "number")

    async def test_state_is_a_single_read_only_bridge_request_with_no_image_fetch(self):
        snapshot = {"sensor": "pocket3_state", "ok": True, "available": True, "connected": True,
                    "valid": True, "fresh": True, "age_ms": 3.0,
                    "controls": {"pan_deg": {"value": 2.0, "minimum": -30, "maximum": 30, "writable": True}}}
        with patch.object(mcp_server, "_bridge_request", return_value=snapshot) as request:
            result = await self.call("observe_pocket3_state", {})
        request.assert_called_once_with("pocket3_state", timeout_ms=1000)
        state = self.text(result)
        self.assertTrue(state["ok"] and state["fresh"])
        self.assertEqual(state["topic"], mcp_server.cfg.pocket3_state_topic)
        self.assertEqual(state["controls"], snapshot["controls"])

    async def test_missing_bridge_state_is_explicitly_unavailable(self):
        failure = {"ok": False, "error": "ROS sensor bridge is not responding", "sensors": {}}
        with patch.object(mcp_server, "_bridge_request", return_value=failure) as request:
            result = await self.call("observe_pocket3_state", {})
        request.assert_called_once()
        state = self.text(result)
        self.assertFalse(state["ok"] or state["fresh"] or state["available"] or state["connected"] or state["valid"])
        self.assertEqual(state["sensor"], "pocket3_state")
        self.assertEqual(state["topic"], mcp_server.cfg.pocket3_state_topic)

    async def test_each_valid_call_sends_one_control_with_an_internal_unique_request_id(self):
        ids = set()
        for name, value in (("pan_deg", -12.5), ("tilt_deg", 8), ("zoom_raw", 125), ("zoom_ratio", 2.5)):
            with self.subTest(control=name):
                reply = {"ok": True, "success": True, "control": name,
                         "physical_arrival_confirmed": False, "applied_value": value}
                cfg = replace(mcp_server.cfg, pocket3_control_timeout_ms=42)
                with patch.object(mcp_server, "cfg", cfg), \
                        patch.object(mcp_server, "_bridge_request", return_value=reply) as request:
                    result = await self.call("set_pocket3_control", {"control": name, "value": value})
                request.assert_called_once()
                args, kwargs = request.call_args
                self.assertEqual(kwargs, {"timeout_ms": 1042})
                payload = json.loads(args[0])
                self.assertEqual(set(payload), {"op", "control", "value", "request_id"})
                self.assertEqual(payload["op"], "pocket3_control")
                self.assertEqual(payload["control"], name)
                self.assertEqual(payload["value"], value)
                uuid.UUID(payload["request_id"])
                ids.add(payload["request_id"])
                self.assertEqual(self.text(result), reply)
        self.assertEqual(len(ids), 4)

    async def test_bad_arguments_are_rejected_locally_without_issuing_a_bridge_request(self):
        invalid = ({}, {"control": "pan_deg"}, {"value": 1},
                   {"control": "roll_deg", "value": 1}, {"control": "pan", "value": 1},
                   {"control": "zoom_raw", "value": 100.5},
                   {"control": "pan_deg", "value": True}, {"control": "pan_deg", "value": "5"},
                   {"control": "pan_deg", "value": math.nan}, {"control": "pan_deg", "value": math.inf},
                   {"control": "pan_deg", "value": -math.inf},
                   {"control": "pan_deg", "value": 1, "request_id": "user-supplied"},
                   {"control": "pan_deg", "value": 1, "extra": 2})
        for arguments in invalid:
            with self.subTest(arguments=arguments), patch.object(mcp_server, "_bridge_request") as request:
                result = await self.call("set_pocket3_control", arguments)
                request.assert_not_called()
                state = self.text(result)
                self.assertTrue(result.model_dump(by_alias=True)["isError"])
                self.assertFalse(state["ok"] or state["success"] or state["may_have_applied"])
                self.assertEqual(state["outcome"], "rejected")

    async def test_bridge_timeout_is_unknown_not_retry_or_false_confirmation(self):
        with patch.object(mcp_server, "_bridge_request", return_value={
                "ok": False, "error": "ROS sensor bridge is not responding", "sensors": {}}) as request:
            result = await self.call("set_pocket3_control", {"control": "zoom_ratio", "value": 2.5})
        request.assert_called_once()
        state = self.text(result)
        self.assertFalse(state["ok"] or state["success"] or state["physical_arrival_confirmed"])
        self.assertTrue(state["may_have_applied"])
        self.assertEqual(state["outcome"], "unknown")
        self.assertEqual(state["requested_value"], 2.5)
        self.assertEqual(state["control"], "zoom_ratio")
        self.assertIn("state", state["message"].lower())
        self.assertIn("retry", state["message"].lower())

    async def test_invalid_timeout_configuration_is_rejected_without_sending_a_command(self):
        for timeout in (math.nan, math.inf, -math.inf, 0, -1, 10001):
            with self.subTest(timeout=timeout):
                cfg = replace(mcp_server.cfg, pocket3_control_timeout_ms=timeout)
                with patch.object(mcp_server, "cfg", cfg), \
                        patch.object(mcp_server, "_bridge_request") as request:
                    result = await self.call("set_pocket3_control", {"control": "pan_deg", "value": 10})
                request.assert_not_called()
                state = self.text(result)
                self.assertTrue(result.model_dump(by_alias=True)["isError"])
                self.assertEqual(state["outcome"], "rejected")
                self.assertFalse(state["ok"] or state["success"] or state["may_have_applied"])
                self.assertIn("POCKET3_CONTROL_TIMEOUT_MS", state["error"])

    async def test_driver_rejection_and_unknown_result_are_returned_without_automatic_retry(self):
        for reply in ({"ok": False, "success": False, "outcome": "rejected", "may_have_applied": False,
                       "message": "Outside current device range", "physical_arrival_confirmed": False},
                      {"ok": False, "success": False, "outcome": "unknown", "may_have_applied": True,
                       "message": "Device response timed out", "physical_arrival_confirmed": False}):
            with self.subTest(reply=reply), patch.object(mcp_server, "_bridge_request", return_value=reply) as request:
                result = await self.call("set_pocket3_control", {"control": "pan_deg", "value": 12})
                request.assert_called_once()
                self.assertEqual(self.text(result), reply)

    async def test_camera_state_health_is_independent_of_fresh_images(self):
        for snapshot in (None, {"available": True, "connected": True, "valid": True, "fresh": True, "ok": True,
                                "age_ms": 4.0},
                         {"available": True, "connected": True, "valid": True, "fresh": False, "ok": False,
                          "age_ms": 3000.0, "error": "state is stale"}):
            with self.subTest(snapshot=snapshot):
                sensors = {"pocket3_image": {"available": True, "fresh": True, "age_ms": 2.0},
                           "pocket3_image_hd": {"available": True, "fresh": True, "age_ms": 2.0},
                           "pocket3_state": snapshot}
                with patch.object(mcp_server, "_bridge_snapshot", return_value={"ok": True, "sensors": sensors}):
                    state = self.text(await self.call("sensor_health", {}))
                self.assertTrue(state["pocket3_image"]["fresh"] and state["pocket3_image_hd"]["fresh"])
                summary = state["pocket3_state"]
                for key in ("available", "connected", "valid", "fresh", "ok"):
                    self.assertEqual(summary[key], bool(snapshot and snapshot.get(key)))
                self.assertEqual(summary["age_ms"], None if snapshot is None else snapshot.get("age_ms"))


class Pocket3ControlIntegrationContractTests(unittest.TestCase):
    def test_state_service_and_timeout_defaults_and_overrides(self):
        config = Path(__file__).resolve().parents[1] / "agent_harness" / "config.py"
        clean = {key: value for key, value in os.environ.items()
                 if not key.startswith(("POCKET3_STATE_", "POCKET3_CONTROL_"))}
        with patch.dict(os.environ, clean, clear=True):
            cfg = runpy.run_path(str(config))["Settings"]()
        self.assertEqual(cfg.pocket3_state_topic, "/sensors/pocket3/state")
        self.assertEqual(cfg.pocket3_state_freshness_ms, 1500)
        self.assertEqual(cfg.pocket3_control_service, "/sensors/pocket3/set_control")
        self.assertEqual(cfg.pocket3_control_timeout_ms, 1500)
        clean.update(POCKET3_STATE_TOPIC="/test/camera/state", POCKET3_STATE_FRESHNESS_MS="500",
                     POCKET3_CONTROL_SERVICE="/test/camera/set", POCKET3_CONTROL_TIMEOUT_MS="800")
        with patch.dict(os.environ, clean, clear=True):
            cfg = runpy.run_path(str(config))["Settings"]()
        self.assertEqual((cfg.pocket3_state_topic, cfg.pocket3_state_freshness_ms,
                          cfg.pocket3_control_service, cfg.pocket3_control_timeout_ms),
                         ("/test/camera/state", 500, "/test/camera/set", 800))

    def test_all_prompts_expose_pocket_without_disabled_advice(self):
        package = Path(__file__).resolve().parents[1] / "agent_harness"
        tree = ast.parse((package / "agent.py").read_text(encoding="utf-8"))
        alias = next(node for node in tree.body if isinstance(node, ast.Assign)
                     and any(isinstance(target, ast.Name) and target.id == "INSTRUCTIONS"
                             for target in node.targets))
        self.assertIsInstance(alias.value, ast.Name)
        self.assertEqual(alias.value.id, "NAV_INSTRUCTIONS")
        prompts = {"UnifiedInstructions": NAV_INSTRUCTIONS}
        tree = ast.parse((package / "navigation.py").read_text(encoding="utf-8"))
        session = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "NavigationSession")
        function = next(node for node in session.body if isinstance(node, ast.FunctionDef) and node.name == "prompt")
        prompts["LegacyNavigationSession.prompt"] = " ".join(
            node.value for node in ast.walk(function) if isinstance(node, ast.Constant) and isinstance(node.value, str))
        self.assertEqual(set(prompts), {"UnifiedInstructions", "LegacyNavigationSession.prompt"})
        for name, prompt in prompts.items():
            with self.subTest(prompt=name):
                for keyword in ("Pocket 3", "1.55", "observe_pocket3_at", "set_pocket3_control"):
                    self.assertIn(keyword, prompt)
                self.assertNotIn("暂时禁用", prompt)
                self.assertNotIn("用户明确恢复前", prompt)



if __name__ == "__main__":
    unittest.main()
