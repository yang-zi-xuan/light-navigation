"""One execution protocol for questions, perception and movement; all offline."""
import os
import tempfile
import unittest
from contextlib import ExitStack
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness import agent as app
from agent_harness import autonomous as core
from agent_harness.navigation import is_navigation_goal
from agent_harness.trace_recorder import build_autonomous_frame, _autonomous_sections
from test_phone_prefetch_navigation import NavigationHarness, finish_call, model_call, step_call, tool_result


def answer_call(answer):
    return model_call("answer_user", {"answer": answer})


class UnifiedHarness(NavigationHarness):
    def __init__(self, directory, script, sensor_handlers=None):
        super().__init__(directory, script, sensor_handlers)
        self.step.handlers["answer_user"] = lambda args: tool_result({"ok": True, "answered": True, **args})

    async def invoke(self, action):
        settings = NS(model="fake", service_tier=None, vln_max_cycles=8, vln_max_seconds=30)
        self.release = Mock()
        self.bridge = Mock(side_effect=AssertionError("A unified-entry test must never contact the execution bridge"))
        with ExitStack() as stack:
            for manager in [
                patch.dict(os.environ, {"VLN_TRACE_RUN_DIR": str(self.directory)}),
                patch.object(app, "_require_api_key", lambda: None), patch.object(app, "Settings", lambda: settings),
                patch.object(app, "_sensor_server", lambda *args, **kwargs: self.sensor),
                patch.object(app, "_step_server", lambda: self.step),
                patch.object(app, "_memory_server", lambda store: self.memory),
                patch.object(app, "Agent", lambda **kwargs: NS(**kwargs)),
                patch.object(app, "Runner", NS(run=self.run_model)),
                patch.object(app, "release_stick", self.release), patch.object(core, "bridge_request", self.bridge),
            ]:
                stack.enter_context(manager)
            result = await action()
        self.bridge.assert_not_called()
        return result


class UnifiedEntryTests(unittest.IsolatedAsyncioTestCase):
    async def test_request_without_navigation_keyword_uses_the_same_perception_and_step_protocol(self):
        request = "帮我找到敞开的门"
        self.assertFalse(is_navigation_goal(request))

        async def script(harness, agent, inputs, state, hooks):
            self.assertEqual(state.goal, request)
            self.assertIn(request, state.own_prompt)
            self.assertNotIn("data:image", str(inputs))
            if state.cycle == 1:
                await harness.response(agent, inputs, state, hooks, [model_call("observe_realsense_color")])
                await harness.response(agent, inputs, state, hooks, [step_call("朝已观察到的门口移动")])
            else:
                await harness.response(agent, inputs, state, hooks, [finish_call("已找到敞开的门")])

        with tempfile.TemporaryDirectory() as directory:
            harness = UnifiedHarness(directory, script, {"observe_realsense_color": tool_result({"ok": True})})
            result = await harness.invoke(lambda: app.chat(request))
        self.assertIn("已找到敞开的门", result)
        self.assertEqual([name for name, _ in harness.sensor.calls], ["observe_realsense_color"])
        self.assertEqual([name for name, _ in harness.step.calls], ["step", "finish_navigation"])
        self.assertEqual([state.batches_used for state in harness.runner_contexts], [1, 0])
        harness.release.assert_called_once()

    async def test_plain_question_answers_without_step_or_motion_cleanup(self):
        question, answer = "机器人向前是哪个轴？", "机器人机身坐标中，向前为 X 正方向。"

        async def script(harness, agent, inputs, state, hooks):
            self.assertEqual(state.goal, question)
            await harness.response(agent, inputs, state, hooks, [answer_call(answer)])

        with tempfile.TemporaryDirectory() as directory:
            harness = UnifiedHarness(directory, script)
            self.assertEqual(await harness.invoke(lambda: app.chat(question)), answer)
        self.assertEqual([name for name, _ in harness.step.calls], ["answer_user"])
        self.assertFalse(harness.sensor.calls)
        self.assertFalse(harness.memory.calls)
        self.assertEqual(len(harness.requests), 1)
        self.assertEqual(harness.runner_contexts[0].terminal_result["kind"], "answer")
        self.assertTrue(harness.runner_contexts[0].terminal_result["receipt"]["answered"])
        harness.release.assert_not_called()

    async def test_interactive_inputs_share_session_cycles_raw_prompt_and_readable_memory(self):
        requests = ["请介绍机身坐标", "刚才的问题和回答还能查到吗？"]
        answers = ["FIRST_ANSWER 原文，保留换行。\nX 向前，Y 向左。", "SECOND_ANSWER 可以从本会话记忆查阅。"]
        contexts = []

        async def script(harness, agent, inputs, state, hooks):
            index = len(contexts)
            self.assertEqual(state.goal, requests[index])
            self.assertEqual(state.cycle, index + 1)
            if contexts:
                first = contexts[0]
                self.assertIs(state.store, first.store)
                self.assertEqual(len(inputs), 3)
                self.assertEqual(inputs[0]["content"], "[上一轮自身新增提示词原文；仅作历史]\n" + first.own_prompt)
                self.assertEqual(inputs[1]["content"], "[第 1 轮最终结果原文]\n" + first.final_text)
                self.assertEqual(answers[0], first.terminal_result["receipt"]["answer"])
                self.assertNotIn("data:image", str(inputs))
                saved = state.store.list_records(kind="round_prompt", cycle=1)["records"]
                self.assertEqual(len(saved), 1)
                original = state.store.get_record(saved[0]["record_id"])["content"]
                self.assertEqual(original, first.own_prompt)
                self.assertIn(requests[0], original)
                terminal = state.store.list_records(kind="round_result", cycle=1)["records"][0]
                self.assertEqual(state.store.get_record(terminal["record_id"])["content"], first.final_text)
            contexts.append(state)
            await harness.response(agent, inputs, state, hooks, [answer_call(answers[index])])

        with tempfile.TemporaryDirectory() as directory:
            harness = UnifiedHarness(directory, script)
            with patch("builtins.input", side_effect=requests + ["exit"]), \
                    patch.object(app, "_new_session", wraps=app._new_session) as factory:
                await harness.invoke(app.interactive)
            factory.assert_called_once_with()
        self.assertEqual(len(contexts), 2)
        self.assertEqual(len({state.store.task_id for state in contexts}), 1)
        self.assertFalse(harness.sensor.calls)
        self.assertEqual([name for name, _ in harness.step.calls], ["answer_user", "answer_user"])
        harness.release.assert_not_called()

    async def test_separate_single_calls_get_independent_task_memory(self):
        async def script(harness, agent, inputs, state, hooks):
            self.assertEqual(state.cycle, 1)
            self.assertEqual(len(inputs), 1)
            await harness.response(agent, inputs, state, hooks, [answer_call("原文回答：" + state.goal)])

        async def two_calls():
            return await app.chat("第一个独立问题"), await app.navigate("第二个独立问题")

        with tempfile.TemporaryDirectory() as directory:
            harness = UnifiedHarness(directory, script)
            results = await harness.invoke(two_calls)
        self.assertEqual(results, ("原文回答：第一个独立问题", "原文回答：第二个独立问题"))
        self.assertEqual(len({state.store.task_id for state in harness.runner_contexts}), 2)
        harness.release.assert_not_called()

    def test_answer_trace_shows_original_answer_and_answered_receipt(self):
        answer = "完整回答第一行。\n第二行继续，保持原文。"
        state = NS(cycle=1, store=None, batch_calls=[], batches_used=0, model_requests=1,
                   prompt_record_ids=["prompt"], model_record_ids=["model"], initial_input=[], final_record_id="final",
                   terminal_result={"kind": "answer", "arguments": {"answer": answer},
                                    "receipt": {"ok": True, "answered": True, "answer": answer}})
        frame = build_autonomous_frame(state)
        text = next(text for title, text in _autonomous_sections(frame) if title == "本轮决策与执行结果")
        self.assertIn("answered=true", text)
        self.assertIn("回答正文：\n" + answer, text)
        self.assertEqual(frame.terminal["receipt"]["answer"], answer)


if __name__ == "__main__":
    unittest.main()
