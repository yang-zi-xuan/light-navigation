"""Model-facing catalogue and dispatch guards, without sensors or motion."""
import copy
import json
import math
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

from agent_harness import lidar_mcp, mcp_server
from agent_harness.navigation_manual import read_manual, section
from agent_harness.legacy_api_contract import tool_description
from agent_harness.memory_store import MemoryStore
import test_autonomous_runtime as support


POCKET_MODEL_TOOLS = {
    "observe_pocket3_image", "observe_pocket3_image_hd", "observe_pocket3_state",
    "observe_pocket3_at", "set_pocket3_control", "robot_camera",
}


class LidarCatalogueTests(unittest.IsolatedAsyncioTestCase):
    async def test_goal_uses_camera_and_route_evidence(self):
        tools = (await lidar_mcp.list_tools(None, None)).tools
        goal = next(tool for tool in tools if tool.name == "set_lidar_goal")
        self.assertEqual(goal.description, tool_description("set_lidar_goal"))
        instructions = read_manual()
        for required in ("手机", "雷达负责底层规划、避障和跟踪",
                         "机身相对米制位移", "同一有效时刻", "无需查看雷达图"):
            self.assertIn(required, instructions)
        schema = getattr(goal, "input_schema", None)
        if schema is None:
            schema = goal.inputSchema
        self.assertEqual(set(schema["properties"]), {"x", "y", "yaw_deg", "reason"})
        self.assertNotIn("set_lidar_goal_pixel", {tool.name for tool in tools})

    def test_compatibility_prompt_keeps_relative_to_map_conversion(self):
        text = section("坐标与选点")
        for required in ("x_goal = pose.x + dx*cos(pose.yaw) - dy*sin(pose.yaw)",
                         "y_goal = pose.y + dx*sin(pose.yaw) + dy*cos(pose.yaw)",
                         "各点位移均相对该位姿", "map 会话重置"):
            self.assertIn(required, text)
        # The compatibility entrypoint imports the shared manual, rather than
        # maintaining a second copy of the coordinate instructions.
        from agent_harness.navigation import NavigationSession
        self.assertIn(read_manual(), NavigationSession("前往目标").prompt())


@unittest.skipIf(support.autonomous is None, "Agents SDK dependencies unavailable")
class LegacyModelSensorPolicyTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.server = support.LocalGuardedServer()
        for name in ("observe_phone_gps", "robot_goal_pixel", "set_lidar_goal_pixel",
                     *sorted(POCKET_MODEL_TOOLS), "observe_lidar"):
            self.server.catalogue.append(support.Tool(
                name=name, description="older backend description", inputSchema={
                    "type": "object", "properties": {
                        "include_image": {"type": "boolean", "default": True},
                        "view": {"type": "string"}}, "additionalProperties": False}))

    def bind_round(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        store = MemoryStore(Path(temporary.name) / "memory", "sensor_policy")
        self.addCleanup(store.close)
        state = support.autonomous.RoundContext(
            1, "查看门前", store, "当前任务", math.inf)
        self.server.bind(state)
        return state

    async def test_older_backend_catalogue_cannot_reexpose_disabled_tools(self):
        for bound in (False, True):
            if bound:
                self.bind_round()
            tools = await self.server.list_tools()
            names = {tool.name for tool in tools}
            self.assertNotIn("observe_phone_gps", names)
            self.assertNotIn("robot_goal_pixel", names)
            self.assertNotIn("set_lidar_goal_pixel", names)
            self.assertFalse(POCKET_MODEL_TOOLS & names)
            lidar = next(tool for tool in tools if tool.name == "observe_lidar")
            schema = getattr(lidar, "input_schema", None)
            if schema is None:
                schema = lidar.inputSchema
            self.assertNotIn("include_image", schema.get("properties", {}))
            self.assertNotIn("view", schema.get("properties", {}))
        original = self.server.catalogue[-1]
        schema = getattr(original, "input_schema", None)
        if schema is None:
            schema = original.inputSchema
        self.assertIn("include_image", schema["properties"])

    async def test_disabled_or_forged_calls_do_not_reach_backend(self):
        for bound in (False, True):
            if bound:
                self.bind_round()
            for name, args in (("observe_phone_gps", {}), ("robot_goal_pixel", {}),
                               ("set_lidar_goal_pixel", {}),
                               ("observe_lidar", {"include_image": True}),
                               ("observe_lidar", {"view": "fused"})):
                result = await self.server.call_tool(name, args)
                self.assertTrue(result.is_error)
                self.assertFalse(support.autonomous.payload(result)["ok"])
        self.assertEqual(self.server.backend_calls, [])

    async def test_stale_pocket_names_are_rejected_with_and_without_model_authorization(self):
        for bound in (False, True):
            state = self.bind_round() if bound else None
            for tool in POCKET_MODEL_TOOLS:
                for name in (tool, "older_backend/" + tool):
                    if state is not None:
                        state.authorize([{"type": "function_call", "name": name,
                                          "call_id": "blocked", "arguments": "{}"}])
                    result = await self.server.call_tool(name, {})
                    self.assertTrue(result.is_error)
                    self.assertEqual(support.autonomous.payload(result)["error"], "tool_temporarily_unavailable")
        self.assertEqual(self.server.backend_calls, [])

    async def test_generic_observation_rejects_pocket_sources_before_backend(self):
        for bound in (False, True):
            state = self.bind_round() if bound else None
            for name in ("robot_observe", "older_backend/robot_observe"):
                for sources in (["pocket3"], ["pocket3_hd"], ["camera_state"],
                                ["phone", "pocket3", "depth"]):
                    arguments = {"sources": sources, "include_state": True}
                    if state is not None:
                        state.authorize([{"type": "function_call", "name": name,
                                          "call_id": "blocked_source", "arguments": json.dumps(arguments)}])
                    result = await self.server.call_tool(name, arguments)
                    self.assertTrue(result.is_error)
                    self.assertEqual(support.autonomous.payload(result)["error"], "source_temporarily_unavailable")
        self.assertEqual(self.server.backend_calls, [])

    async def test_generic_observation_filters_source_enum_without_mutating_backend_schema(self):
        schema = {"type": "object", "properties": {
            "sources": {"type": "array", "minItems": 1, "maxItems": 4,
                        "items": {"type": "string", "enum": ["phone", "pocket3", "pocket3_hd", "camera_state", "depth"],
                                  "description": "backend item meaning"}},
            "include_state": {"type": "boolean", "default": False},
            "new_backend_field": {"type": "string", "enum": ["a", "b"]}},
            "required": ["sources", "new_backend_field"], "additionalProperties": False,
            "x-backend-constraint": {"retained": True}}
        expected = copy.deepcopy(schema)
        expected["properties"]["sources"]["items"]["enum"] = ["phone", "depth"]
        tool = support.Tool(name="older_backend/robot_observe", description="backend description", inputSchema=schema)
        self.server.catalogue.append(tool)
        original = tool.model_dump(by_alias=True)
        for bound in (False, True):
            if bound:
                self.bind_round()
            tools = await self.server.list_tools()
            exposed = next(value for value in tools if value.name == tool.name)
            exposed_schema = exposed.model_dump(by_alias=True)["inputSchema"]
            self.assertEqual(exposed_schema, expected)
            self.assertEqual(tool.model_dump(by_alias=True), original)

    async def test_generic_observation_with_only_disabled_sources_is_hidden(self):
        tool = support.Tool(name="robot_observe", description="old source catalogue", inputSchema={
            "type": "object", "properties": {"sources": {"type": "array", "items": {
                "type": "string", "enum": ["pocket3", "pocket3_hd", "camera_state"]}}}})
        self.server.catalogue.append(tool)
        original = tool.model_dump(by_alias=True)
        for bound in (False, True):
            state = self.bind_round() if bound else None
            if state is not None:
                state.tool_schemas[tool.name] = original
            names = {value.name for value in await self.server.list_tools()}
            self.assertNotIn(tool.name, names)
            if state is not None:
                self.assertNotIn(tool.name, state.tool_schemas)
            self.assertEqual(tool.model_dump(by_alias=True), original)

    async def test_allowed_state_read_explicitly_disables_backend_image(self):
        result = await self.server.call_tool("observe_lidar", {})
        self.assertTrue(support.autonomous.payload(result)["ok"])
        self.assertEqual(self.server.backend_calls, [("observe_lidar", {"include_image": False})])
        state = self.bind_round()
        state.authorize([{"type": "function_call", "name": "observe_lidar",
                          "call_id": "state_read", "arguments": json.dumps({})}])
        result = await self.server.call_tool("observe_lidar", {})
        self.assertTrue(support.autonomous.payload(result)["ok"])
        self.assertEqual(self.server.backend_calls[-1], ("observe_lidar", {"include_image": False}))


class SensorPocketPolicyTests(unittest.IsolatedAsyncioTestCase):
    async def test_public_catalogue_hides_pocket_tools(self):
        tools = (await mcp_server.list_tools(None, None)).tools
        self.assertFalse(POCKET_MODEL_TOOLS & {tool.name for tool in tools})

    async def test_public_calls_reject_pocket_before_retained_dispatch(self):
        with patch.object(mcp_server, "_dispatch_tool", new=AsyncMock()) as dispatch:
            for name in POCKET_MODEL_TOOLS:
                result = await mcp_server.call_tool(None, SimpleNamespace(name=name, arguments={}))
                self.assertTrue(result.model_dump(by_alias=True)["isError"])
                self.assertEqual(json.loads(result.content[0].text)["error"], "tool_disabled")
            dispatch.assert_not_awaited()


if __name__ == "__main__":
    unittest.main()
