"""Application-level navigation contracts, with real guards and an offline model."""
import tempfile
import time
import unittest
from unittest.mock import AsyncMock, patch

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness import agent as app
from test_phone_prefetch_navigation import (
    FakeResult, NavigationHarness, finish_call, model_call, step_call, tool_result,
)


class AutonomousNavigationTests(unittest.IsolatedAsyncioTestCase):
    async def test_initial_input_has_no_picture_and_direct_step_calls_no_sensor(self):
        async def script(harness, agent, inputs, state, hooks):
            self.assertTrue(all(isinstance(item["content"], str) for item in inputs))
            self.assertNotIn("data:image", str(inputs))
            self.assertNotIn("input_image", str(inputs))
            self.assertEqual(state.batches_used, 0)
            self.assertFalse(harness.sensor.calls)
            self.assertFalse(harness.memory.calls)
            await harness.response(agent, inputs, state, hooks,
                                   [step_call("沿已知方向前进") if state.cycle == 1 else finish_call()])

        with tempfile.TemporaryDirectory() as directory:
            harness = NavigationHarness(directory, script)
            self.assertIn("导航成功", await harness.run())
        self.assertEqual(len(harness.requests), 2)
        self.assertEqual(len(harness.runner_contexts), 2)
        self.assertFalse(harness.sensor.calls)
        self.assertFalse(harness.memory.calls)
        self.assertEqual(harness.runner_contexts[0].terminal_result["batches_used"], 0)
        self.assertEqual(harness.runner_contexts[0].model_requests, 1)

    async def test_next_round_has_only_previous_own_prompt_and_last_two_results_verbatim(self):
        own_prompts, final_results = [], []
        private_tool_text = "PRIVATE_INTERMEDIATE_OBSERVATION_NOT_A_FINAL_RESULT"

        async def script(harness, agent, inputs, state, hooks):
            cycle = state.cycle
            expected = []
            if own_prompts:
                expected.append({"role": "user", "content": "[上一轮自身新增提示词原文；仅作历史]\n" + own_prompts[-1]})
            for index, result in enumerate(final_results[-2:]):
                old_cycle = cycle - len(final_results[-2:]) + index
                expected.append({"role": "user", "content": f"[第 {old_cycle} 轮最终结果原文]\n" + result})
            expected.append({"role": "user", "content": state.own_prompt})
            self.assertEqual(inputs, expected)
            self.assertNotIn("data:image", str(inputs))
            if cycle > 1:
                self.assertNotIn(private_tool_text, str(inputs))
                self.assertNotIn("上一轮自身新增提示词原文", state.own_prompt)
            if cycle >= 4:
                self.assertNotIn("FINAL_REASON_1", str(inputs))
            own_prompts.append(state.own_prompt)
            if cycle == 1:
                await harness.response(agent, inputs, state, hooks, [model_call("observe_d435")])
            await harness.response(agent, inputs, state, hooks,
                                   [finish_call() if cycle == 5 else step_call(f"FINAL_REASON_{cycle}")])
            if cycle < 5:
                final_results.append(state.final_text)

        with tempfile.TemporaryDirectory() as directory:
            harness = NavigationHarness(directory, script, {"observe_d435": tool_result(
                {"ok": True, "center_m": 3.0, "note": private_tool_text})})
            self.assertIn("导航成功", await harness.run())
            store = harness.read_store()
            try:
                prompts = store.list_records(kind="round_prompt")["records"]
                self.assertEqual([store.get_record(item["record_id"])["content"] for item in prompts], own_prompts)
                results = store.list_records(kind="round_result")["records"]
                self.assertEqual([store.get_record(item["record_id"])["content"] for item in results[:4]], final_results)
                observations = store.list_records(kind="tool_result", source="observe_d435")["records"]
                self.assertIn(private_tool_text, str(store.get_record(observations[0]["record_id"])["content"]))
            finally:
                store.close()

    async def test_plain_text_retry_keeps_the_same_context_and_acquisition_budget(self):
        first_state = None

        async def script(harness, agent, inputs, state, hooks):
            nonlocal first_state
            if state.cycle == 2:
                await harness.response(agent, inputs, state, hooks, [finish_call()])
                return
            if first_state is None:
                first_state = state
                await harness.response(agent, inputs, state, hooks, [model_call("observe_phone_navigation")])
                self.assertEqual(state.batches_used, 1)
                await harness.response(agent, inputs, state, hooks, text="PLAIN_TEXT_WITHOUT_A_TERMINAL_TOOL")
                return FakeResult(inputs, "PLAIN_TEXT_WITHOUT_A_TERMINAL_TOOL")
            self.assertIs(state, first_state)
            self.assertEqual(state.batches_used, 1)
            self.assertEqual(state.model_requests, 2)
            self.assertIn("PLAIN_TEXT_WITHOUT_A_TERMINAL_TOOL", str(inputs))
            await harness.response(agent, inputs, state, hooks, [model_call("observe_realsense_color")])
            self.assertEqual(state.batches_used, 2)
            await harness.response(agent, inputs, state, hooks, [step_call()])

        with tempfile.TemporaryDirectory() as directory:
            harness = NavigationHarness(directory, script,
                                        {"observe_phone_navigation": tool_result({"ok": False, "navigable": False}),
                                         "observe_realsense_color": tool_result({"ok": True})})
            self.assertIn("导航成功", await harness.run())
        self.assertIs(harness.runner_contexts[0], harness.runner_contexts[1])
        self.assertEqual(harness.runner_contexts[0].terminal_result["batches_used"], 2)
        self.assertEqual(harness.runner_contexts[0].model_requests, 4)
        self.assertEqual([state.cycle for state in harness.runner_contexts], [1, 1, 2])

    async def test_one_arrival_tool_ends_the_task_without_a_second_confirmation_round(self):
        async def script(harness, agent, inputs, state, hooks):
            await harness.response(agent, inputs, state, hooks, [finish_call("已到门口")])

        with tempfile.TemporaryDirectory() as directory:
            harness = NavigationHarness(directory, script)
            self.assertIn("导航成功：已到门口", await harness.run())
        self.assertEqual(len(harness.requests), 1)
        self.assertEqual(len(harness.runner_contexts), 1)
        self.assertFalse(harness.sensor.calls)
        self.assertEqual(harness.step.calls[0][0], "finish_navigation")
        harness.release.assert_not_called()

    async def test_wait_uses_only_remaining_deadline_instead_of_full_action_duration(self):
        observed_deadline, waits = [], []

        def accept(args):
            deadline = time.monotonic() + 1.5
            observed_deadline.append(deadline)
            return tool_result({"ok": True, "accepted": True, **args, "deadline_monotonic_s": deadline})

        async def sleep(seconds):
            expected = max(0, observed_deadline[-1] + .4 - time.monotonic())
            self.assertAlmostEqual(seconds, expected, delta=.1)
            self.assertLess(seconds, 2.0)
            waits.append(seconds)

        async def script(harness, agent, inputs, state, hooks):
            await harness.response(agent, inputs, state, hooks,
                                   [step_call(duration_s=20) if state.cycle == 1 else finish_call()])

        with tempfile.TemporaryDirectory() as directory, patch.object(app.asyncio, "sleep", side_effect=sleep):
            harness = NavigationHarness(directory, script, step_handler=accept)
            self.assertIn("导航成功", await harness.run())
        self.assertEqual(len(waits), 1)

    async def test_expired_action_deadline_adds_no_second_wait(self):
        async def script(harness, agent, inputs, state, hooks):
            await harness.response(agent, inputs, state, hooks,
                                   [step_call(duration_s=20) if state.cycle == 1 else finish_call()])

        with tempfile.TemporaryDirectory() as directory, patch.object(app.asyncio, "sleep", new_callable=AsyncMock) as sleep:
            harness = NavigationHarness(directory, script)
            self.assertIn("导航成功", await harness.run())
        sleep.assert_not_awaited()
