"""Exercise provider tool-choice differences through the actual application loop."""
from contextlib import ExitStack
import copy
import json
import os
from pathlib import Path
import socket
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from agent_harness.memory_store import MemoryStore

try:
    # Importing the application can probe an optional local proxy. Never let a
    # provider-compatibility regression test access that proxy or the network.
    with patch.object(socket, "create_connection", side_effect=OSError("offline test")), \
            patch.object(socket.socket, "connect", side_effect=OSError("offline test")):
        from agents import RunConfig
        from openai.types.responses import ResponseReasoningItem
        import test_autonomous_runtime as support
        if support.autonomous is None:
            raise ModuleNotFoundError("MCP dependencies unavailable", name="mcp")
        from test_image_context_entry import AppImageServer, app
        from test_image_context_runtime import image_bytes, assert_api_items
        from test_phone_prefetch_navigation import picture
except ModuleNotFoundError as exc:
    if exc.name not in {"agents", "mcp", "openai", "PIL"}:
        raise
    support = None


if support is not None and support.autonomous is not None:
    class ProviderModel(support.Model):
        """A real SDK Model with a provider name and deterministic public output."""
        def __init__(self, name, script):
            self.name, self.script, self.requests = name, script, []

        def __str__(self):
            return self.name

        async def get_response(self, system_instructions, input, model_settings, tools, output_schema,
                               handoffs, tracing, **kwargs):
            request = {"input": copy.deepcopy(input), "settings": copy.deepcopy(model_settings),
                       "tools": {tool.name for tool in tools}}
            self.requests.append(request)
            output = self.script(len(self.requests), request)
            return support.ModelResponse(output=output, usage=support.Usage(),
                                         response_id="offline_provider_" + str(len(self.requests)))

        async def stream_response(self, *args, **kwargs):
            raise AssertionError("These offline provider tests never stream or call an API")
            yield


def plain(number):
    return support.ResponseOutputMessage(id="plain_" + str(number), type="message", role="assistant", status="completed",
        content=[support.ResponseOutputText(type="output_text", text="公开响应：尚未选择终结工具。", annotations=[])])


@unittest.skipIf(support is None or support.autonomous is None, "Agents SDK/MCP/Pillow dependencies unavailable")
class ProviderCompatibilityTests(unittest.IsolatedAsyncioTestCase):
    async def invoke(self, directory, model, *, cycles=4):
        self.sensor, self.step, self.memory = [AppImageServer(kind) for kind in ("sensor", "step", "memory")]
        self.original = picture("orange")
        self.sensor.responses["observe_phone_image"] = support.native_result({"ok": True, "fresh": True}, image=self.original)
        self.release = Mock()
        self.bridge = Mock(side_effect=AssertionError("A provider test must not contact the robot bridge"))
        self.network = Mock(side_effect=AssertionError("A provider test must not access the network"))
        settings = SimpleNamespace(model=model, service_tier="ultrafast", reasoning_effort="max",
                                   vln_max_cycles=cycles, vln_max_seconds=30)
        with ExitStack() as stack:
            for manager in [
                patch.dict(os.environ, {"VLN_TRACE_RUN_DIR": str(directory), "OPENAI_AGENTS_DISABLE_TRACING": "1"}),
                patch.object(app, "_require_api_key", lambda: None), patch.object(app, "Settings", lambda: settings),
                patch.object(app, "_sensor_server", lambda *args, **kwargs: self.sensor),
                patch.object(app, "_step_server", lambda: self.step),
                patch.object(app, "_memory_server", lambda store: self.memory),
                patch.object(app, "release_stick", self.release),
                patch.object(support.autonomous, "bridge_request", self.bridge),
                patch.object(socket, "create_connection", self.network), patch.object(socket.socket, "connect", self.network),
                patch.object(app, "RunConfig", lambda **kwargs: RunConfig(tracing_disabled=True, **kwargs)),
            ]:
                stack.enter_context(manager)
            result = await app.run_task("按当前信息自主观察或回答")
        self.network.assert_not_called()
        self.bridge.assert_not_called()
        expected = "auto" if str(model).lower().startswith("deepseek-") else "required"
        for request in model.requests:
            assert_api_items(self, request["input"])
            self.assertEqual(request["settings"].tool_choice, expected)
            self.assertTrue(request["settings"].parallel_tool_calls)
            self.assertEqual(request["settings"].reasoning.effort, "max")
            if expected == "auto":
                self.assertIsNone(request["settings"].extra_args)
            else:
                self.assertEqual(request["settings"].extra_args["service_tier"], "ultrafast")
        return result

    async def test_deepseek_and_gpt_keep_choice_image_policy_and_provider_api_state_across_plain_retry(self):
        for name in ("DeepSeek-Flash", "gpt-6-astra"):
            with self.subTest(provider=name), tempfile.TemporaryDirectory() as directory:
                states = []
                public_marker = "PUBLIC_PROVIDER_SUMMARY"
                opaque_marker = "OPAQUE_PROVIDER_API_STATE"

                def script(number, request):
                    state = self.sensor.round_context
                    states.append(state)
                    self.assertEqual(state.cycle, 1)
                    self.assertEqual(state.model_requests, number)
                    self.assertEqual(state.batch_limit, 4)
                    if number == 1:
                        self.assertFalse(image_bytes(request["input"]))
                        return [support.function_call("observe_phone_image", {}, "provider_image")]
                    self.assertEqual(state.batches_used, 1)
                    if number == 2:
                        self.assertEqual(image_bytes(request["input"]), [self.original])
                        # This is public API structure plus an opaque API token,
                        # not an attempted reconstruction of private reasoning.
                        reasoning = ResponseReasoningItem(id="provider_reasoning_state", type="reasoning",
                            summary=[{"type": "summary_text", "text": public_marker}],
                            encrypted_content=opaque_marker, status="completed")
                        return [reasoning, plain(number)]
                    self.assertEqual(number, 3)
                    self.assertFalse(image_bytes(request["input"]))
                    items = [item for item in request["input"] if isinstance(item, dict) and item.get("type") == "reasoning"]
                    self.assertEqual(len(items), 1)
                    self.assertEqual(items[0]["id"], "provider_reasoning_state")
                    self.assertEqual(items[0]["summary"][0]["text"], public_marker)
                    self.assertEqual(items[0]["encrypted_content"], opaque_marker)
                    return [support.function_call("answer_user", {"answer": "兼容流程完成"}, "provider_answer")]

                model = ProviderModel(name, script)
                result = await self.invoke(directory, model)
                self.assertEqual(result, "兼容流程完成")
                self.assertEqual(len(model.requests), 3)
                self.assertTrue(all(state is states[0] for state in states))
                self.assertEqual(states[-1].batches_used, 1)
                self.assertEqual([name for name, _ in self.sensor.backend_calls], ["observe_phone_image"])
                self.assertEqual([name for name, _ in self.step.backend_calls], ["answer_user"])
                self.assertFalse(self.memory.backend_calls)
                self.release.assert_not_called()
                store = MemoryStore.open_readonly(states[0].store.directory, states[0].store.task_id)
                try:
                    raw = "\n".join(json.dumps(store.get_record(item["record_id"])["content"], ensure_ascii=False)
                                    for item in store.list_records(limit=100)["records"])
                    self.assertIn(public_marker, raw)
                    self.assertNotIn(opaque_marker, raw)
                    record = store.list_records(kind="tool_result", source="observe_phone_image")["records"][0]
                    self.assertEqual(store.get_image(record["image_ids"][0])[1], self.original)
                    self.assertEqual(len(store.list_records(kind="model_request")["records"]), 3)
                finally:
                    store.close()

    async def test_accepted_step_ends_real_entry_round_without_extra_model_request_for_either_provider(self):
        for name in ("deepseek-flash", "gpt-6-astra"):
            with self.subTest(provider=name), tempfile.TemporaryDirectory() as directory:
                states = []

                def script(number, request):
                    self.assertEqual(number, 1, "An accepted step must not request a final-model reply")
                    state = self.sensor.round_context
                    states.append(state)
                    self.assertEqual((state.batch_limit, state.batches_used), (4, 0))
                    return [support.function_call("step", {**support.STEP_ARGS, "lx": 0, "ly": 0, "rx": 0}, "provider_step")]

                model = ProviderModel(name, script)
                result = await self.invoke(directory, model, cycles=1)
                self.assertEqual(len(model.requests), 1)
                self.assertEqual(states[0].terminal_result["kind"], "step")
                self.assertTrue(states[0].terminal_result["receipt"]["accepted"])
                self.assertIn("总轮数上限", result)
                self.assertEqual([name for name, _ in self.step.backend_calls], ["step"])
                self.assertFalse(self.sensor.backend_calls)
                self.assertFalse(self.memory.backend_calls)
                self.release.assert_called_once()

    async def test_continuous_plain_output_stops_at_four_requests_without_an_action_for_either_provider(self):
        for name in ("DeepSeek-Flash", "gpt-6-astra"):
            with self.subTest(provider=name), tempfile.TemporaryDirectory() as directory:
                states = []

                def script(number, request):
                    self.assertLessEqual(number, 4)
                    state = self.sensor.round_context
                    states.append(state)
                    self.assertEqual((state.cycle, state.batch_limit, state.batches_used), (1, 4, 0))
                    return [plain(number)]

                model = ProviderModel(name, script)
                result = await self.invoke(directory, model)
                self.assertEqual(len(model.requests), 4)
                self.assertTrue(all(state is states[0] for state in states))
                self.assertEqual(states[-1].model_requests, 4)
                self.assertEqual(states[-1].terminal_result["kind"], "error")
                self.assertIn("上限", result)
                self.assertFalse(self.sensor.backend_calls)
                self.assertFalse(self.step.backend_calls)
                self.assertFalse(self.memory.backend_calls)
                self.release.assert_not_called()

    async def test_spent_batches_remain_spent_after_auto_mode_plain_retry(self):
        states = []

        def script(number, request):
            state = self.sensor.round_context
            states.append(state)
            self.assertEqual(state.cycle, 1)
            self.assertEqual(state.batch_limit, 4)
            if number <= 2:
                self.assertEqual(state.batches_used, number - 1)
                return [support.function_call("observe_realsense_color", {}, "observation_" + str(number))]
            self.assertEqual(state.batches_used, 2)
            if number == 3:
                return [plain(number)]
            self.assertEqual(request["tools"], {"step", "finish_navigation", "answer_user"})
            self.assertEqual(number, 4)
            return [support.function_call("answer_user", {"answer": "两批后重试回答"}, "budget_answer")]

        model = ProviderModel("DeepSeek-Flash", script)
        with tempfile.TemporaryDirectory() as directory:
            result = await self.invoke(directory, model)
        self.assertEqual(result, "两批后重试回答")
        self.assertEqual(len(model.requests), 4)
        self.assertTrue(all(state is states[0] for state in states))
        self.assertEqual(states[-1].batches_used, 2)
        self.assertEqual([name for name, _ in self.sensor.backend_calls], ["observe_realsense_color"] * 2)
        self.assertEqual([name for name, _ in self.step.backend_calls], ["answer_user"])
        self.release.assert_not_called()


if __name__ == "__main__":
    unittest.main()
