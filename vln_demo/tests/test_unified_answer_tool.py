import importlib.util
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agent_harness.autonomous_prompt import NAV_INSTRUCTIONS


class UnifiedPromptTests(unittest.TestCase):
    def test_unified_model_can_answer_observe_or_execute_without_a_classifier(self):
        self.assertIn("统一具身助手", NAV_INSTRUCTIONS)
        self.assertIn("不需要先做一次模式分类", NAV_INSTRUCTIONS)
        self.assertIn("用 answer_user 直接回答", NAV_INSTRUCTIONS)
        self.assertIn("不因信息缺失或工具错误终止任务", NAV_INSTRUCTIONS)
        self.assertIn("不默认移动", NAV_INSTRUCTIONS)
        self.assertIn("不要为了完成回答发送全零 step", NAV_INSTRUCTIONS)
        self.assertIn("实际导航任务已经完成时", NAV_INSTRUCTIONS)

    def test_shared_observation_and_motion_manual_are_preserved(self):
        for term in ("本轮最多获取 4 批信息", "失败或超时也计入", "memory_read_image",
                     "原文、图片和回执自动归档", "已知ID直接memory_read", "默认输入不附图片",
                     "640×360", "1280×720", "Pocket 3暂时禁用", "用户明确恢复前", "1.0 到 60.0 秒",
                     "GPS 不表示机身朝向", "0.5 米/秒"):
            self.assertIn(term, NAV_INSTRUCTIONS)
        self.assertIn("回答类请求用 answer_user", NAV_INSTRUCTIONS)


@unittest.skipUnless(importlib.util.find_spec("mcp"), "MCP dependency is not installed")
class UnifiedAnswerToolTests(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):
        from agent_harness import step_server
        cls.server = step_server

    async def test_answer_schema_is_available_beside_unchanged_movement_tools(self):
        tools = (await self.server.list_tools(None, None)).tools
        by_name = {tool.name: tool for tool in tools}
        self.assertEqual(set(by_name), {"step", "finish_navigation", "answer_user"})
        schema = by_name["answer_user"].model_dump(by_alias=True)["inputSchema"]
        self.assertEqual(schema["required"], ["answer"])
        self.assertFalse(schema["additionalProperties"])
        self.assertEqual(schema["properties"]["answer"]["type"], "string")
        self.assertEqual(schema["properties"]["answer"]["minLength"], 1)
        step_schema = by_name["step"].model_dump(by_alias=True)["inputSchema"]
        self.assertEqual(step_schema["properties"]["duration_s"]["maximum"], 60.0)
        self.assertEqual(set(step_schema["required"]), {"lx", "ly", "rx", "duration_s", "reason"})
        finish_schema = by_name["finish_navigation"].model_dump(by_alias=True)["inputSchema"]
        self.assertEqual(finish_schema["properties"]["status"]["enum"], ["arrived", "stopped"])

    async def test_answer_and_clarification_preserve_full_text_without_bridge_access(self):
        for answer in ("你好，我可以查看相机画面并回答问题。", "你希望我实际走到门口，还是只说明路线？",
                       "  完整原文\n" + "回答内容" * 10000 + "\n  "):
            with self.subTest(length=len(answer)), patch.object(self.server, "bridge_request") as bridge:
                result = await self.server.call_tool(None, SimpleNamespace(
                    name="answer_user", arguments={"answer": answer}))
            bridge.assert_not_called()
            self.assertFalse(getattr(result, "is_error", getattr(result, "isError", False)))
            self.assertEqual(json.loads(result.content[0].text), {
                "ok": True, "answered": True, "answer": answer})

    async def test_invalid_answer_is_not_a_completion_and_never_reaches_bridge(self):
        for arguments in (None, [], {}, {"answer": ""}, {"answer": " \n\t"},
                          {"answer": True}, {"answer": 5}, {"answer": None},
                          {"answer": "ok", "duration_s": 20}):
            with self.subTest(arguments=arguments), patch.object(self.server, "bridge_request") as bridge:
                result = await self.server.call_tool(None, SimpleNamespace(
                    name="answer_user", arguments=arguments))
            bridge.assert_not_called()
            self.assertTrue(getattr(result, "is_error", getattr(result, "isError", False)))
            data = json.loads(result.content[0].text)
            self.assertFalse(data["ok"])
            self.assertFalse(data["answered"])


if __name__ == "__main__":
    unittest.main()
