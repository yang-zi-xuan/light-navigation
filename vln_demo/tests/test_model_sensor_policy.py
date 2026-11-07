"""Model-facing catalogue and dispatch guards, without sensors or motion."""
import json
import math
from pathlib import Path
import tempfile
import unittest

from agent_harness import lidar_mcp
from agent_harness.memory_store import MemoryStore
import test_autonomous_runtime as support


class LidarCatalogueTests(unittest.IsolatedAsyncioTestCase):
    async def test_goal_uses_camera_and_route_evidence(self):
        tools = (await lidar_mcp.list_tools(None, None)).tools
        goal = next(tool for tool in tools if tool.name == "set_lidar_goal")
        self.assertIn("Pocket 3", goal.description)
        self.assertIn("1.55", goal.description)
        self.assertIn("low-level path planning, avoidance and tracking", goal.description)
        for required in ("both final goals and necessary intermediate points", "relative to the robot",
                         "rotate body-relative forward/left offsets", "pose.yaw (radians)",
                         "then add pose.x/y", "without a radar image"):
            self.assertIn(required, goal.description)
        self.assertNotIn("wide-field", goal.description)
        self.assertNotIn("displayed", goal.description)
        schema = getattr(goal, "input_schema", None)
        if schema is None:
            schema = goal.inputSchema
        self.assertEqual(set(schema["properties"]), {"x", "y", "yaw_deg", "reason"})
        self.assertNotIn("set_lidar_goal_pixel", {tool.name for tool in tools})

    def test_compatibility_prompt_keeps_relative_to_map_conversion(self):
        text = (Path(__file__).resolve().parents[1] / "agent_harness" / "navigation.py").read_text(encoding="utf-8")
        for required in ("终点和必要中间点", "相对自身的位置", "当前pose.yaw（弧度）",
                         "机身相对前/左位移旋转到map坐标系", "再加pose.x/y", "直接下发"):
            self.assertIn(required, text)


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
