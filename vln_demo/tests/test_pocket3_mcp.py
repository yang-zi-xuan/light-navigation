import ast
import base64
from dataclasses import replace
import json
import os
from pathlib import Path
import runpy
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from agent_harness import mcp_server, ros_sensor_bridge
from agent_harness.autonomous_prompt import NAV_INSTRUCTIONS
from agent_harness.config import Settings


POCKET_TOOLS = (
    ("observe_pocket3_image", "pocket3_image", "/sensors/pocket3/image_low_raw", 640, 360),
    ("observe_pocket3_image_hd", "pocket3_image_hd", "/sensors/pocket3/image_hd_raw", 1280, 720),
)


class Pocket3McpTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        phone = patch.object(mcp_server, "_phone_context", return_value={})
        phone.start()
        self.addCleanup(phone.stop)

    async def test_both_streams_are_discoverable_alongside_existing_phone_tools(self):
        tools = (await mcp_server.list_tools(None, None)).tools
        names = [tool.name for tool in tools]
        self.assertEqual(len(names), len(set(names)))
        self.assertTrue({
            "observe_pocket3_image", "observe_pocket3_image_hd", "observe_phone_image",
            "observe_phone_image_hd", "observe_phone_history",
            "observe_phone_navigation", "observe_realsense_color", "sensor_health",
        } <= set(names))
        by_name = {tool.name: tool for tool in tools}
        for name, _, _, _, _ in POCKET_TOOLS:
            with self.subTest(tool=name):
                schema = by_name[name].model_dump(by_alias=True)["inputSchema"]
                self.assertEqual(schema["properties"], {})
                self.assertFalse(schema["additionalProperties"])
                self.assertNotIn("DISABLED", by_name[name].description)
                self.assertIn("1.55 m", by_name[name].description)

    async def test_each_call_fetches_only_selected_stream_and_one_image_with_metadata(self):
        for tool, command, topic, width, height in POCKET_TOOLS:
            with self.subTest(tool=tool):
                jpeg = (command + "-jpeg").encode("ascii")
                frame = {
                    "ok": True, "available": True, "fresh": True, "sensor": command,
                    "topic": topic, "frame_id": "pocket3_optical_frame",
                    "stamp_ns": 1234567890123456789, "receive_time_ns": 9876543210,
                    "header": {"frame_id": "pocket3_optical_frame",
                               "stamp": {"sec": 1234567890, "nanosec": 123456789}},
                    "width": width, "height": height, "jpeg_width": width, "jpeg_height": height,
                    "encoding": "bgr8", "age_ms": 12.0, "source_age_ms": 16.0,
                    "freshness_limit_ms": 2500.0,
                    "jpeg_base64": base64.b64encode(jpeg).decode("ascii"), "mime_type": "image/jpeg",
                }
                expected = {key: value for key, value in frame.items() if key not in {"jpeg_base64", "mime_type"}}
                with patch.object(mcp_server, "_bridge_request", return_value=frame) as request:
                    result = await mcp_server.call_tool(None, SimpleNamespace(name=tool, arguments={}))
                request.assert_called_once_with(command, timeout_ms=1500)
                self.assertEqual([part.type for part in result.content], ["text", "image"])
                self.assertEqual(json.loads(result.content[0].text), expected)
                image = result.content[1]
                self.assertEqual(image.model_dump(by_alias=True)["mimeType"], "image/jpeg")
                self.assertEqual(base64.b64decode(image.data), jpeg)

    async def test_unavailable_or_stale_stream_never_returns_jpeg_or_requests_another_stream(self):
        failures = (
            {"ok": False, "available": False, "fresh": False, "error": "No color frame received"},
            {"ok": False, "available": True, "fresh": False, "age_ms": 3000.0, "error": "color frame is stale"},
            {"ok": False, "available": True, "fresh": False, "age_ms": 1.0,
             "source_age_ms": 5000.0, "error": "source frame is stale"},
            {"ok": False, "error": "ROS sensor bridge is not responding", "sensors": {}},
        )
        for tool, command, _, _, _ in POCKET_TOOLS:
            for failure in failures:
                with self.subTest(tool=tool, error=failure["error"]):
                    # An unusable bridge response must not expose even a mistakenly retained JPEG.
                    payload = dict(failure, jpeg_base64=base64.b64encode(b"stale-jpeg").decode("ascii"),
                                   mime_type="image/jpeg")
                    with patch.object(mcp_server, "_bridge_request", return_value=payload) as request:
                        result = await mcp_server.call_tool(None, SimpleNamespace(name=tool, arguments={}))
                    request.assert_called_once_with(command, timeout_ms=1500)
                    self.assertEqual([part.type for part in result.content], ["text"])
                    state = json.loads(result.content[0].text)
                    self.assertFalse(state["ok"])
                    self.assertFalse(state["fresh"])
                    self.assertEqual(state["sensor"], command)
                    self.assertEqual(state["error"], failure["error"])
                    self.assertNotIn("jpeg_base64", state)

    async def test_existing_phone_and_realsense_tool_routing_is_unchanged(self):
        for tool, command in (
            ("observe_phone_image", "phone_image"),
            ("observe_phone_image_hd", "phone_image_hd"),
            ("observe_realsense_color", "realsense_color"),
        ):
            with self.subTest(tool=tool):
                payload = {"ok": True, "sensor": command, "jpeg_base64": "anBlZw==", "mime_type": "image/jpeg"}
                with patch.object(mcp_server, "_bridge_request", return_value=payload) as request:
                    result = await mcp_server.call_tool(None, SimpleNamespace(name=tool, arguments={}))
                request.assert_called_once_with(command, timeout_ms=1500)
                self.assertEqual(json.loads(result.content[0].text)["sensor"], command)
                self.assertEqual([part.type for part in result.content], ["text", "image"])

    async def test_health_tracks_low_hd_and_phone_independently(self):
        fresh = {"available": True, "fresh": True, "age_ms": 20.0, "source_age_ms": 25.0}
        stale = {"available": True, "fresh": False, "age_ms": 3100.0, "source_age_ms": 3105.0,
                 "error": "color frame is stale"}
        source_stale = {"available": True, "fresh": False, "age_ms": 2.0, "source_age_ms": 5000.0,
                        "error": "source frame is stale"}
        missing = {"available": False, "fresh": False, "error": "No color frame received"}
        for low, hd in ((fresh, None), (None, fresh), (fresh, stale), (source_stale, fresh), (missing, missing)):
            with self.subTest(low=low, hd=hd):
                sensors = {"phone_image": {"age_ms": 5.0}, "phone_image_hd": {"age_ms": 5.0},
                           "pocket3_image": low, "pocket3_image_hd": hd}
                with patch.object(mcp_server, "_bridge_snapshot", return_value={"ok": True, "sensors": sensors}):
                    result = await mcp_server.call_tool(None, SimpleNamespace(name="sensor_health", arguments={}))
                state = json.loads(result.content[0].text)
                self.assertTrue(state["phone_image"]["fresh"])
                self.assertTrue(state["phone_image_hd"]["fresh"])
                for key, record in (("pocket3_image", low), ("pocket3_image_hd", hd)):
                    self.assertEqual(state[key]["available"], bool(record and record.get("available")))
                    self.assertEqual(state[key]["fresh"], bool(record and record.get("fresh")))
                    self.assertEqual(state[key]["age_ms"], None if record is None else record.get("age_ms"))

    async def test_bridge_down_reports_both_pocket_streams_unavailable(self):
        with patch.object(mcp_server, "_bridge_snapshot", return_value={
            "ok": False, "error": "ROS sensor bridge is not responding", "sensors": {},
        }):
            result = await mcp_server.call_tool(None, SimpleNamespace(name="sensor_health", arguments={}))
        self.assertEqual([part.type for part in result.content], ["text"])
        state = json.loads(result.content[0].text)
        self.assertFalse(state["ros_bridge"])
        for key in ("pocket3_image", "pocket3_image_hd"):
            self.assertFalse(state[key]["available"])
            self.assertFalse(state[key]["fresh"])


class Pocket3SettingsTests(unittest.TestCase):
    def settings_from_environment(self, overrides):
        clean = {key: value for key, value in os.environ.items() if not key.startswith("POCKET3_IMAGE_")}
        clean.update(overrides)
        with patch.dict(os.environ, clean, clear=True):
            namespace = runpy.run_path(str(Path(__file__).resolve().parents[1] / "agent_harness" / "config.py"))
            return namespace["Settings"]()

    def test_defaults_subscribe_only_two_native_resolution_low_rate_topics(self):
        cfg = self.settings_from_environment({})
        self.assertEqual(cfg.pocket3_image_topic, "/sensors/pocket3/image_low_raw")
        self.assertEqual(cfg.pocket3_image_hd_topic, "/sensors/pocket3/image_hd_raw")
        self.assertEqual(cfg.pocket3_image_max_width, 0)
        self.assertEqual(cfg.pocket3_image_hd_max_width, 0)
        self.assertEqual(cfg.pocket3_image_jpeg_quality, 90)
        self.assertEqual(cfg.pocket3_image_hd_jpeg_quality, 95)
        self.assertEqual(cfg.pocket3_image_freshness_ms, 2500.0)
        self.assertEqual(cfg.pocket3_image_hd_freshness_ms, 2500.0)
        self.assertNotEqual(cfg.pocket3_image_topic, "/sensors/pocket3/image_raw")
        self.assertNotEqual(cfg.pocket3_image_hd_topic, "/sensors/pocket3/image_raw")

    def test_environment_overrides_each_stream_independently(self):
        cfg = self.settings_from_environment({
            "POCKET3_IMAGE_TOPIC": "/test/pocket/low", "POCKET3_IMAGE_MAX_WIDTH": "320",
            "POCKET3_IMAGE_JPEG_QUALITY": "85", "POCKET3_IMAGE_FRESHNESS_MS": "1800",
            "POCKET3_IMAGE_HD_TOPIC": "/test/pocket/hd", "POCKET3_IMAGE_HD_MAX_WIDTH": "960",
            "POCKET3_IMAGE_HD_JPEG_QUALITY": "92", "POCKET3_IMAGE_HD_FRESHNESS_MS": "2100",
        })
        self.assertEqual((cfg.pocket3_image_topic, cfg.pocket3_image_max_width,
                          cfg.pocket3_image_jpeg_quality, cfg.pocket3_image_freshness_ms),
                         ("/test/pocket/low", 320, 85, 1800.0))
        self.assertEqual((cfg.pocket3_image_hd_topic, cfg.pocket3_image_hd_max_width,
                          cfg.pocket3_image_hd_jpeg_quality, cfg.pocket3_image_hd_freshness_ms),
                         ("/test/pocket/hd", 960, 92, 2100.0))

    def test_bridge_passes_all_pocket_settings_to_ros_node(self):
        cfg = replace(Settings(),
                      pocket3_image_topic="/test/pocket/low", pocket3_image_max_width=320,
                      pocket3_image_jpeg_quality=85, pocket3_image_freshness_ms=1800.0,
                      pocket3_image_hd_topic="/test/pocket/hd", pocket3_image_hd_max_width=960,
                      pocket3_image_hd_jpeg_quality=92, pocket3_image_hd_freshness_ms=2100.0)

        class StopBeforeRosStart(Exception):
            pass

        with patch.object(ros_sensor_bridge, "ROS_AVAILABLE", True), \
                patch.object(ros_sensor_bridge, "Settings", return_value=cfg), \
                patch.object(ros_sensor_bridge, "rclpy", SimpleNamespace(init=Mock())), \
                patch.object(ros_sensor_bridge, "RosSensorNode", side_effect=StopBeforeRosStart) as node:
            with self.assertRaises(StopBeforeRosStart):
                ros_sensor_bridge.main()
        node.assert_called_once()
        for prefix in ("pocket3_image", "pocket3_image_hd"):
            for suffix in ("topic", "max_width", "jpeg_quality", "freshness_ms"):
                key = prefix + "_" + suffix
                self.assertEqual(node.call_args.kwargs[key], getattr(cfg, key))


class Pocket3PromptTests(unittest.TestCase):
    def test_active_and_legacy_prompts_expose_pocket_observation_and_controls(self):
        package = Path(__file__).resolve().parents[1] / "agent_harness"
        agent_tree = ast.parse((package / "agent.py").read_text(encoding="utf-8"))
        alias = next(node for node in agent_tree.body if isinstance(node, ast.Assign)
                     and any(isinstance(target, ast.Name) and target.id == "INSTRUCTIONS"
                             for target in node.targets))
        self.assertIsInstance(alias.value, ast.Name)
        self.assertEqual(alias.value.id, "NAV_INSTRUCTIONS")
        prompts = {"UnifiedInstructions": NAV_INSTRUCTIONS}
        navigation_tree = ast.parse((package / "navigation.py").read_text(encoding="utf-8"))
        session = next(node for node in navigation_tree.body
                       if isinstance(node, ast.ClassDef) and node.name == "NavigationSession")
        prompt = next(node for node in session.body if isinstance(node, ast.FunctionDef) and node.name == "prompt")
        prompts["LegacyNavigationSession.prompt"] = " ".join(
            node.value for node in ast.walk(prompt) if isinstance(node, ast.Constant) and isinstance(node.value, str))
        self.assertEqual(set(prompts), {"UnifiedInstructions", "LegacyNavigationSession.prompt"})
        for name, prompt in prompts.items():
            with self.subTest(prompt=name):
                for keyword in ("Pocket 3", "1.55", "observe_pocket3_at", "set_pocket3_control"):
                    self.assertIn(keyword, prompt)
                self.assertNotIn("暂时禁用", prompt)
                self.assertNotIn("用户明确恢复前", prompt)



if __name__ == "__main__":
    unittest.main()
