"""Model-facing catalogue and dispatch guards, without sensors or motion."""
import json
import math
from pathlib import Path
import tempfile
import unittest

from agent_harness import lidar_mcp
from agent_harness.navigation_manual import read_manual, section
from agent_harness.legacy_api_contract import tool_description
from agent_harness.memory_store import MemoryStore
import test_autonomous_runtime as support


class LidarCatalogueTests(unittest.IsolatedAsyncioTestCase):
    async def test_goal_uses_camera_and_route_evidence(self):
        tools = (await lidar_mcp.list_tools(None, None)).tools
        goal = next(tool for tool in tools if tool.name == "set_lidar_goal")
        self.assertEqual(goal.description, tool_description("set_lidar_goal"))
        instructions = read_manual()
        for required in ("Pocket", "1.55", "雷达负责底层规划、避障和跟踪",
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
        for name in ("observe_phone_gps", "robot_goal_pixel", "set_lidar_goal_pixel", "observe_lidar"):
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
            self.assertIn("observe_pocket3_state", names)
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


if __name__ == "__main__":
    unittest.main()
