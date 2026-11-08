"""Run the real application/SDK against in-process fake MCP transport only."""
from contextlib import ExitStack
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness import agent as app
from agent_harness.memory_store import MemoryStore
from test_phone_prefetch_navigation import picture
import test_autonomous_runtime as support
from test_image_context_runtime import DynamicImageModel, annotation, summarized, image_bytes, assert_api_items, request_text


if support.autonomous is not None:
    class AppImageServer(support.LocalGuardedServer):
        def __init__(self, kind):
            support.autonomous.GuardedMCPServer.__init__(self, params={"command": "never-launched"},
                name="offline-app-" + kind, require_approval="never")
            self.backend_calls, self.responses = [], {}
            self.catalogue = [tool for tool in support.tool_catalogue() if (
                (tool.name in support.autonomous.TERMINAL_TOOLS) if kind == "step"
                else tool.name.startswith("memory_") if kind == "memory"
                else tool.name not in support.autonomous.TERMINAL_TOOLS and not tool.name.startswith("memory_"))]
            self.on_step = None

        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            return False

        async def _backend_call(self, name, arguments, meta=None):
            if name == "step" and self.on_step is not None:
                self.on_step(self.round_context, arguments)
            return await super()._backend_call(name, arguments, meta)


@unittest.skipIf(support.autonomous is None, "Agents SDK/MCP dependencies unavailable")
class ImageContextEntryTests(unittest.IsolatedAsyncioTestCase):
    async def invoke(self, directory, model, action, *, on_step=None):
        self.sensor, self.step, self.memory = [AppImageServer(kind) for kind in ("sensor", "step", "memory")]
        self.step.on_step = on_step
        self.original = picture("orange")
        self.sensor.responses["observe_phone_image"] = support.native_result({"ok": True, "fresh": True}, image=self.original)
        self.release = Mock()
        self.bridge = Mock(side_effect=AssertionError("An image-context entry test must not contact a real bridge"))
        settings = SimpleNamespace(model=model, service_tier=None, reasoning_effort=None,
                                   vln_max_cycles=4, vln_max_seconds=30)
        with ExitStack() as stack:
            for manager in [patch.dict(os.environ, {"VLN_TRACE_RUN_DIR": str(directory), "OPENAI_AGENTS_DISABLE_TRACING": "1"}),
                patch.object(app, "_require_api_key", lambda: None), patch.object(app, "Settings", lambda: settings),
                patch.object(app, "_sensor_server", lambda *args, **kwargs: self.sensor),
                patch.object(app, "_step_server", lambda: self.step),
                patch.object(app, "_memory_server", lambda store: self.memory),
                patch.object(app, "release_stick", self.release), patch.object(support.autonomous, "bridge_request", self.bridge)]:
                stack.enter_context(manager)
            result = await action()
        self.bridge.assert_not_called()
        for request in model.requests:
            assert_api_items(self, request["input"])
        return result

    def current_image_id(self):
        state = self.sensor.round_context
        records = state.store.list_records(kind="tool_result", source="observe_phone_image", limit=100)["records"]
        return records[-1]["image_ids"][0]

    async def test_step_archives_summary_without_a_final_model_call_and_next_round_clears_visual_context(self):
        states, image_ids = [], []

        def script(number, request):
            state = self.sensor.round_context
            states.append(state)
            if number == 1:
                self.assertEqual(state.cycle, 1)
                self.assertFalse(image_bytes(request["input"]))
                return [support.function_call("observe_phone_image", {}, "round_one_image")]
            if number == 2:
                self.assertEqual(state.cycle, 1)
                self.assertEqual(image_bytes(request["input"]), [self.original])
                aid = self.current_image_id()
                image_ids.append(aid)
                self.assertEqual([item["image_id"] for item in state.image_requests[-1]["images"]], [aid])
                return [support.function_call("step", {**support.STEP_ARGS, "lx": 0, "ly": 0, "rx": 0,
                    "reason": "保持原地，下一轮重新判断", "image_context": annotation([
                        summarized(aid, "ROUND_ONE_SCENE", "ROUND_ONE_IMAGE_SUMMARY_NOT_FOR_NEXT_ROUND")])}, "round_one_step")]
            self.assertEqual(number, 3, "There must be no extra final-model request after the accepted step")
            self.assertEqual(state.cycle, 2)
            self.assertFalse(image_bytes(request["input"]))
            self.assertNotIn("ROUND_ONE_IMAGE_SUMMARY_NOT_FOR_NEXT_ROUND", request_text(request))
            self.assertNotIn("ROUND_ONE_SCENE", request_text(request))
            return [support.function_call("answer_user", {"answer": "两轮处理完成"}, "round_two_answer")]

        model = DynamicImageModel(script)

        def before_step(state, arguments):
            self.assertNotIn("image_context", arguments)
            latest = state.store.latest_image_annotation(image_ids[0])
            self.assertEqual(latest["summary"], "ROUND_ONE_IMAGE_SUMMARY_NOT_FOR_NEXT_ROUND")
            self.assertEqual(len(model.requests), 2)

        with tempfile.TemporaryDirectory() as directory:
            result = await self.invoke(directory, model, lambda: app.run_task("继续观察再判断"), on_step=before_step)
            self.assertEqual(result, "两轮处理完成")
            self.assertEqual(len(model.requests), 3)
            self.assertEqual([state.cycle for state in states], [1, 1, 2])
            store = MemoryStore.open_readonly(states[0].store.directory, states[0].store.task_id)
            try:
                self.assertEqual(store.get_image(image_ids[0])[1], self.original)
                self.assertEqual(store.latest_image_annotation(image_ids[0])["label"], "ROUND_ONE_SCENE")
            finally:
                store.close()
        self.release.assert_called_once()
        self.assertEqual([name for name, _ in self.sensor.backend_calls], ["observe_phone_image"])
        self.assertEqual([name for name, _ in self.step.backend_calls], ["step", "answer_user"])
        self.assertFalse(self.memory.backend_calls)

    async def test_plain_text_protocol_retry_cannot_reintroduce_an_image_from_to_input_list(self):
        states = []

        def script(number, request):
            state = self.sensor.round_context
            states.append(state)
            self.assertEqual(state.cycle, 1)
            if number == 1:
                return [support.function_call("observe_phone_image", {}, "retry_image")]
            if number == 2:
                self.assertEqual(image_bytes(request["input"]), [self.original])
                # The provider omitted a terminal tool. The app's existing
                # protocol retry uses result.to_input_list(); image policy must
                # still remove this old picture without a summary-correction run.
                return [support.ResponseOutputMessage(id="plain_retry_message", type="message", role="assistant", status="completed",
                    content=[support.ResponseOutputText(type="output_text", text="已有观察结果，尚未选择终结工具。", annotations=[])])]
            self.assertEqual(number, 3)
            self.assertFalse(image_bytes(request["input"]))
            self.assertEqual(state.batches_used, 1)
            return [support.function_call("answer_user", {"answer": "协议重试后直接回答"}, "retry_answer")]

        model = DynamicImageModel(script)
        with tempfile.TemporaryDirectory() as directory:
            result = await self.invoke(directory, model, lambda: app.chat("看看目前的情况并说明"))
        self.assertEqual(result, "协议重试后直接回答")
        self.assertEqual(len(model.requests), 3)
        self.assertIs(states[0], states[-1])
        self.assertEqual(states[-1].batches_used, 1)
        self.release.assert_not_called()
        self.assertEqual([name for name, _ in self.sensor.backend_calls], ["observe_phone_image"])
        self.assertEqual([name for name, _ in self.step.backend_calls], ["answer_user"])


if __name__ == "__main__":
    unittest.main()
