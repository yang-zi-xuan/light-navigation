import json
import tempfile
import time
import unittest
from types import SimpleNamespace as NS

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness import agent as app
from agent_harness.trace_recorder import build_frame
from test_phone_prefetch_navigation import NavigationHarness, finish_call, model_call, step_call, tool_result


def tool(name, value, call_id):
    return [NS(type="tool_call_item", call_id=call_id, tool_name=name, raw_item={"arguments": "{}"}),
            NS(type="tool_call_output_item", call_id=call_id, raw_item=None,
               output=[{"type": "text", "text": json.dumps(value)}])]


def camera(pan, stamp):
    return {"sensor": "pocket3_observation", "ok": True, "resolution": "hd",
            "requested_position": {"pan_deg": pan, "tilt_deg": 0},
            "reported_position": {"pan_deg": pan, "tilt_deg": 0},
            "state_confirmed_at_unix_ns": stamp - 1,
            "images": {"hd": {"ok": True, "fresh": True, "post_aim_frame": True, "stamp_ns": stamp}}}


def command(rx=0):
    return {"ok": True, "accepted": True, "lx": 0, "ly": 0, "rx": rx,
            "duration_s": 1, "deadline_monotonic_s": time.monotonic() - 10}


class GimbalSearchIntegrationTests(unittest.IsolatedAsyncioTestCase):
    async def test_model_observes_then_waits_or_turns_without_legacy_search_stops(self):
        requests = []

        async def script(harness, agent, user_input, state, hooks):
            requests.append(user_input)
            if state.cycle == 1:
                await harness.response(agent, user_input, state, hooks, [model_call("observe_realsense_color")])
                await harness.response(agent, user_input, state, hooks,
                                       [step_call("本轮选择静止等待", lx=0, ly=0, rx=0)])
            elif state.cycle == 2:
                history = "\n".join(item["content"] for item in user_input[:-1])
                self.assertIn("本轮选择静止等待", history)
                self.assertNotIn("data:image", history)
                self.assertNotIn("连续无新方向新图", history)
                await harness.response(agent, user_input, state, hooks,
                                       [step_call("换一个机身方向继续任务", lx=0, ly=0, rx=.8)])
            else:
                await harness.response(agent, user_input, state, hooks, [finish_call()])

        with tempfile.TemporaryDirectory() as directory:
            harness = NavigationHarness(directory, script, {"observe_realsense_color": tool_result({"ok": True})})
            result = await harness.run()
        self.assertIn("导航成功", result)
        self.assertIn("共 1 段", result)
        self.assertEqual(len(requests), 3)
        self.assertEqual([state.batches_used for state in harness.runner_contexts], [1, 0, 0])

    def test_trace_distinguishes_accepted_zero_from_movement_or_rejection(self):
        for payload, idle in [(command(), True), (command(rx=.8), False),
                              ({**command(), "ok": False, "accepted": False}, False)]:
            with self.subTest(payload=payload):
                frame = build_frame(NS(name="VLN Navigator"), "mock",
                                    NS(new_items=tool("step", payload, "step"), final_output=""))
                snap = next(item for item in frame.texts if item.name == "step")
                self.assertEqual("静止观察" in snap.label, idle)

    def test_navigation_prompt_shares_current_rules_with_backend_duration_distinction(self):
        instructions = app.NAV_INSTRUCTIONS
        self.assertNotIn("寻找参照物时同样把", instructions)
        self.assertNotIn("参照物不在已看到的画面里时，用 |rx|", instructions)
        self.assertNotIn("不要为了寻找参照物转动机身", instructions)
        self.assertIn("只补取会改变规划或行动的必要信息", instructions)
        from agent_harness.navigation_manual import read_manual
        from agent_harness.legacy_api_contract import tool_description
        self.assertEqual(instructions, read_manual())
        self.assertIn('1–60', tool_description('step'))
        self.assertIn('段间不停', tool_description('robot_move'))
