import importlib.util
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agent_harness.autonomous_prompt import NAV_INSTRUCTIONS, instructions_for_backend


class AutonomousPromptTests(unittest.TestCase):
    def test_active_contract_uses_autonomous_sources_and_terminal_tools(self):
        self.assertIn("本轮最多获取 4 批信息", NAV_INSTRUCTIONS)
        self.assertIn("已有信息足够即决策", NAV_INSTRUCTIONS)
        self.assertIn("没有每轮必须获取新图的要求", NAV_INSTRUCTIONS)
        self.assertIn("memory_read_image", NAV_INSTRUCTIONS)
        self.assertIn("全零 step 也结束本轮", NAV_INSTRUCTIONS)
        self.assertIn("finish_navigation(status=arrived", NAV_INSTRUCTIONS)
        for old_rule in ("寻找参照物时同样把", "尚未找到就发送", "verdict 只能是",
                         "8 轮", "连续 3 轮", "第一圈 verdict 用 confirm"):
            self.assertNotIn(old_rule, NAV_INSTRUCTIONS)

    def test_observation_contract_enables_pocket_and_keeps_camera_limits(self):
        for term in ("1.05米", "640×360", "1280×720", "center_m", "彩色图不是深度图",
                     "地理方向不表示机身朝向", "1.55米", "独立云台",
                     "observe_pocket3_at", "set_pocket3_control", "横滚roll", "俯仰tilt"):
            self.assertIn(term, NAV_INSTRUCTIONS)
        for removed in ("暂时禁用", "用户明确恢复前", "雷达广视角", "observe_phone_gps", "map_fused"):
            self.assertNotIn(removed, NAV_INSTRUCTIONS)


    def test_lidar_targets_transform_body_offsets_using_one_pose_before_dispatch(self):
        prompt = instructions_for_backend("lidar")
        for term in ("前dx、左dy", "同一有效时刻", "pose.yaw旋转到map", "再加pose.x/y",
                     "证据充分即下发", "每个点", "明确坐标来源", "不凭相机像素猜测米距",
                     "map会话重置后重新建立坐标依据"):
            self.assertIn(term, prompt)
        self.assertLess(prompt.index("pose.yaw旋转到map"), prompt.index("再加pose.x/y"))


@unittest.skipUnless(importlib.util.find_spec("mcp"), "MCP dependency is not installed")
class FinishNavigationToolTests(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):
        from agent_harness import step_server
        cls.server = step_server

    async def test_finish_is_exposed_with_explicit_terminal_statuses(self):
        tools = (await self.server.list_tools(None, None)).tools
        finish = next(tool for tool in tools if tool.name == "finish_navigation")
        schema = finish.model_dump(by_alias=True)["inputSchema"]
        self.assertEqual(schema["properties"]["status"]["enum"], ["arrived", "stopped"])
        self.assertEqual(set(schema["required"]), {"status", "reason"})
        self.assertFalse(schema["additionalProperties"])

    async def test_finish_preserves_reason_and_never_contacts_execution_bridge(self):
        reason = "已经到达用户指定的门口。\n" + "原文说明" * 7000 + "  "
        for status in ("arrived", "stopped"):
            with self.subTest(status=status), patch.object(self.server, "bridge_request") as bridge:
                result = await self.server.call_tool(None, SimpleNamespace(
                    name="finish_navigation", arguments={"status": status, "reason": reason}))
            bridge.assert_not_called()
            self.assertFalse(getattr(result, "is_error", getattr(result, "isError", False)))
            self.assertEqual(json.loads(result.content[0].text), {
                "ok": True, "finished": True, "status": status, "reason": reason})

    async def test_malformed_finish_cannot_be_treated_as_completion(self):
        invalid = [None, [], {}, {"status": "arrived"}, {"status": "arrived", "reason": "  \n"},
                   {"status": "arrived", "reason": 3}, {"status": "arrived", "reason": True},
                   {"status": "confirm", "reason": "old completion protocol"},
                   {"status": {"arrived": True}, "reason": "invalid status"},
                   {"status": "stopped", "reason": "stop", "duration_s": 20}]
        for arguments in invalid:
            with self.subTest(arguments=arguments), patch.object(self.server, "bridge_request") as bridge:
                result = await self.server.call_tool(None, SimpleNamespace(
                    name="finish_navigation", arguments=arguments))
            bridge.assert_not_called()
            self.assertTrue(getattr(result, "is_error", getattr(result, "isError", False)))
            payload = json.loads(result.content[0].text)
            self.assertFalse(payload["ok"])
            self.assertFalse(payload["finished"])

    async def test_step_still_passes_only_execution_fields_to_bridge(self):
        receipt = {"ok": True, "accepted": True, "duration_s": 20,
                   "lx": 0, "ly": .8, "rx": 0, "deadline_monotonic_s": 120}
        with patch.object(self.server, "bridge_request", return_value=receipt) as bridge:
            result = await self.server.call_tool(None, SimpleNamespace(name="step", arguments={
                "lx": 0, "ly": .8, "rx": 0, "duration_s": 20, "reason": "约8米，估计0.5m/s，规划16秒"}))
        bridge.assert_called_once_with({"op": "step", "lx": 0, "ly": .8, "rx": 0, "duration_s": 20})
        self.assertFalse(getattr(result, "is_error", getattr(result, "isError", False)))
        self.assertEqual(json.loads(result.content[0].text), receipt)


if __name__ == "__main__":
    unittest.main()
