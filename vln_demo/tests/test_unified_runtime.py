"""Unified model decisions through the real SDK, with all hardware transport fake."""
import base64
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from agent_harness.memory_store import MemoryStore
from agent_harness.navigation import is_navigation_goal

import test_autonomous_runtime as support


@unittest.skipIf(support.autonomous is None, "Agents SDK/MCP dependencies are unavailable in this environment")
class UnifiedRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.store = MemoryStore(Path(temporary.name) / "task", "unified_runtime")
        self.addCleanup(self.store.close)
        self.server = support.LocalGuardedServer()
        blocker = patch.object(support.autonomous, "bridge_request", side_effect=AssertionError("real bridge access forbidden"))
        self.bridge = blocker.start()
        self.addCleanup(blocker.stop)

    async def run_unified(self, user_text, script, *, checkpoint=None):
        state, inputs = support.autonomous.initial_context(user_text, 1, self.store, None, [])
        state.deadline = math.inf
        self.server.bind(state)
        model = support.ScriptedModel(script, checkpoint=checkpoint)
        agent = support.Agent(
            name="Offline unified assistant", model=model,
            instructions=lambda context, _: context.context.own_prompt + "\n" + context.context.budget_text(),
            model_settings=support.ModelSettings(parallel_tool_calls=True),
            mcp_servers=[self.server], tool_use_behavior=support.autonomous.terminal_output,
        )
        result = await support.Runner.run(agent, inputs, context=state, hooks=support.autonomous.NavigationHooks(),
                                          max_turns=10, run_config=support.RunConfig(tracing_disabled=True))
        return state, model, result

    async def test_plain_question_answers_in_one_request_without_observation_or_motion(self):
        answer = "你好，我可以回答问题，也可以按需观察环境。\n" + "保留回答原文。" * 1000
        state, model, result = await self.run_unified("请介绍一下你能做什么", [
            [support.function_call("answer_user", {"answer": answer}, "plain_answer")],
        ])
        self.assertEqual(len(model.requests), 1)
        self.assertEqual(self.server.backend_calls, [("answer_user", {"answer": answer})])
        self.assertEqual(state.batches_used, 0)
        self.assertFalse(state.step_dispatched)
        self.assertEqual(state.terminal_result["kind"], "answer")
        self.assertEqual(state.terminal_result["receipt"]["answer"], answer)
        self.assertEqual(json.loads(result.final_output)["receipt"]["answer"], answer)
        records = self.store.list_records(kind="round_result")["records"]
        self.assertEqual(len(records), 1)
        self.assertIn(answer, json.loads(self.store.get_record(records[0]["record_id"])["content"])["receipt"]["answer"])
        self.assertNotIn("data:image", str(model.requests[0]["input"]))
        self.bridge.assert_not_called()

    async def test_visual_question_observes_then_answers_without_dispatched_step(self):
        original_jpeg = b"\xff\xd8\xffoffline image bytes"
        self.server.responses["observe_phone_image"] = support.native_result(
            {"ok": True, "stamp_ns": 123456, "width": 640, "height": 360}, image=original_jpeg)
        answer = "根据刚才取得的画面，门位于右侧。"
        state, model, _ = await self.run_unified("看看眼前画面，告诉我门在哪里", [
            [support.function_call("observe_phone_image", {"view": "overview"}, "visual_observation")],
            [support.function_call("answer_user", {"answer": answer}, "visual_answer")],
        ])
        self.assertEqual(len(model.requests), 2)
        self.assertEqual([name for name, _ in self.server.backend_calls], ["observe_phone_image", "answer_user"])
        self.assertEqual(state.batches_used, 1)
        self.assertFalse(state.step_dispatched)
        self.assertEqual(state.terminal_result["kind"], "answer")
        self.assertIn("data:image/jpeg;base64," + base64.b64encode(original_jpeg).decode("ascii"), str(model.requests[1]["input"]))
        self.bridge.assert_not_called()

    async def test_command_without_legacy_navigation_keyword_uses_same_model_flow_and_sixty_second_step(self):
        from agent_harness.vln_stick import STEP_DURATION_MAX_S

        user_text = "面朝左边那扇门"
        self.assertFalse(is_navigation_goal(user_text))
        arguments = {**support.STEP_ARGS, "ly": 0.0, "rx": -0.5, "duration_s": 60.0, "reason": "按任务调整机身朝向"}
        state, model, _ = await self.run_unified(user_text, [
            [support.function_call("step", arguments, "no_keyword_command")],
        ])
        self.assertEqual(STEP_DURATION_MAX_S, 60.0)
        self.assertEqual(len(model.requests), 1)
        self.assertEqual(state.goal, user_text)
        self.assertEqual(state.terminal_result["kind"], "step")
        self.assertEqual(state.terminal_result["receipt"]["duration_s"], 60.0)
        self.assertTrue(state.step_dispatched)
        self.assertEqual([name for name, _ in self.server.backend_calls], ["step"])
        self.assertEqual(state.batches_used, 0)
        self.bridge.assert_not_called()

    async def test_step_and_answer_in_one_response_are_both_blocked_before_transport(self):
        def checkpoint(request_number):
            if request_number == 2:
                self.assertEqual(self.server.backend_calls, [])
                self.assertFalse(self.server.round_context.step_dispatched)
                self.assertEqual(self.server.round_context.batches_used, 0)

        state, model, _ = await self.run_unified("请说明你将做什么", [
            [support.function_call("step", support.STEP_ARGS, "mixed_step"),
             support.function_call("answer_user", support.ANSWER_ARGS, "mixed_answer")],
            [support.function_call("answer_user", support.ANSWER_ARGS, "corrected_answer")],
        ], checkpoint=checkpoint)
        self.assertEqual(len(model.requests), 2)
        self.assertEqual([call["dispatch_error"] for call in state.batch_calls[:2]], ["mixed_action_batch"] * 2)
        self.assertEqual([name for name, _ in self.server.backend_calls], ["answer_user"])
        self.assertFalse(state.step_dispatched)
        self.bridge.assert_not_called()

    async def test_last_reasoning_request_can_answer_without_forcing_a_step(self):
        state, model, _ = await self.run_unified("请比较几个方向，再向我说明", [
            [support.function_call("observe_phone_image", {"view": "one"}, "answer_batch1")],
            [support.function_call("observe_phone_image", {"view": "two"}, "answer_batch2")],
            [support.function_call("observe_phone_image", {"view": "three"}, "answer_batch3")],
            [support.function_call("answer_user", support.ANSWER_ARGS, "after_budget_answer")],
        ])
        self.assertEqual(len(model.requests), 4)
        self.assertEqual(model.requests[-1]["tools"], {"step", "finish_navigation", "answer_user"})
        self.assertEqual(state.batches_used, 3)
        self.assertEqual(state.terminal_result["kind"], "answer")
        self.assertFalse(state.step_dispatched)
        self.assertNotIn("step", [name for name, _ in self.server.backend_calls])
        self.bridge.assert_not_called()


if __name__ == "__main__":
    unittest.main()
