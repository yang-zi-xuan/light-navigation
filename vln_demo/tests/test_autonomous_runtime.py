"""Exercise the real Agents SDK loop with deterministic, network-free model output."""
import base64
import copy
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

from agent_harness.memory_store import MemoryStore

try:
    from agents import Agent, ModelSettings, RunConfig, Runner
    from agents.items import ModelResponse
    from agents.models.interface import Model
    from agents.usage import Usage
    from mcp.types import CallToolResult, ImageContent, TextContent, Tool
    from openai.types.responses import ResponseFunctionToolCall, ResponseOutputMessage, ResponseOutputText
    from agent_harness import autonomous
except ModuleNotFoundError as exc:
    if exc.name not in {"agents", "mcp", "openai"}:
        raise
    autonomous = None
    Model = object


STEP_ARGS = {"lx": 0.0, "ly": 0.8, "rx": 0.0, "duration_s": 2.0, "reason": "沿已知方向向前"}
FINISH_ARGS = {"reason": "已经完成任务", "success": True}
ANSWER_ARGS = {"answer": "这是无需机身动作的回答。"}


def native_result(data, image=None):
    content = [TextContent(type="text", text=json.dumps(data, ensure_ascii=False))]
    if image is not None:
        content.append(ImageContent(type="image", data=base64.b64encode(image).decode("ascii"), mimeType="image/jpeg"))
    return CallToolResult(content=content, isError=data.get("ok") is False)


def function_call(name, arguments, number):
    return ResponseFunctionToolCall(type="function_call", name=name, arguments=json.dumps(arguments, ensure_ascii=False),
                                    call_id=f"call_{number}", id=f"fc_{number}")


def tool_catalogue():
    def tool(name, properties, required=None):
        schema = {"type": "object", "properties": properties, "additionalProperties": False}
        if required:
            schema["required"] = required
        return Tool(name=name, description="offline test tool", inputSchema=schema)
    return [
        tool("observe_phone_image", {"view": {"type": "string"}}),
        tool("observe_realsense_color", {}),
        tool("observe_livox", {}),
        tool("step", {"lx": {"type": "number"}, "ly": {"type": "number"}, "rx": {"type": "number"},
                      "duration_s": {"type": "number", "minimum": 1, "maximum": 20}, "reason": {"type": "string"}}, list(STEP_ARGS)),
        tool("finish_navigation", {"reason": {"type": "string"}, "success": {"type": "boolean"}}, list(FINISH_ARGS)),
        tool("answer_user", {"answer": {"type": "string"}}, ["answer"]),
        tool("memory_read", {"record_id": {"type": "string"}, "offset": {"type": "integer"},
                             "limit": {"type": "integer"}}, ["record_id"]),
        tool("memory_read_image", {"image_id": {"type": "string"}}, ["image_id"]),
        tool("memory_overview", {}),
    ]


class ScriptedModel(Model):
    """Actual SDK Model interface; never instantiates a provider or HTTP client."""
    def __init__(self, outputs, checkpoint=None):
        self.outputs = list(outputs)
        self.requests = []
        self.checkpoint = checkpoint

    def __str__(self):
        return "offline-scripted-model"

    async def get_response(self, system_instructions, input, model_settings, tools, output_schema,
                           handoffs, tracing, **kwargs):
        self.requests.append({"tools": {tool.name for tool in tools}, "input": copy.deepcopy(input),
                              "system_prompt": system_instructions})
        if self.checkpoint:
            self.checkpoint(len(self.requests))
        if not self.outputs:
            raise AssertionError("Runner made an unexpected extra model request after a terminal tool")
        return ModelResponse(output=self.outputs.pop(0), usage=Usage(), response_id=f"offline_{len(self.requests)}")

    async def stream_response(self, *args, **kwargs):
        raise AssertionError("streaming is not used in these network-free tests")
        yield  # Make this the asynchronous iterator required by Model.


if autonomous is not None:
    class LocalGuardedServer(autonomous.GuardedMCPServer):
        """Keep the real application guard, substituting only the MCP transport."""
        def __init__(self):
            super().__init__(params={"command": "never-launched"}, name="offline-guarded-tools", require_approval="never")
            self.catalogue = tool_catalogue()
            self.backend_calls = []
            self.responses = {}

        async def list_tools(self, run_context=None, agent=None):
            # Execute GuardedMCPServer.list_tools itself, including its dynamic
            # budget filtering; only replace the SDK's remote list operation.
            with patch.object(autonomous.MCPServerStdio, "list_tools", new=AsyncMock(return_value=self.catalogue)):
                return await super().list_tools(run_context, agent)

        async def _backend_call(self, name, arguments, meta=None):
            self.backend_calls.append((name, copy.deepcopy(arguments)))
            prepared = self.responses.get(name)
            if isinstance(prepared, list):
                prepared = prepared.pop(0)
            if isinstance(prepared, BaseException):
                raise prepared
            if prepared is not None:
                return prepared
            if name == "step":
                return native_result({"ok": True, "accepted": True, **arguments,
                                      "deadline_monotonic_s": 1000.0})
            if name == "finish_navigation":
                return native_result({"ok": True, "finished": True, **arguments})
            if name == "answer_user":
                return native_result({"ok": True, "answered": True, **arguments})
            if name == "memory_read":
                return native_result({"ok": True, **self.round_context.store.read_text(**arguments)})
            if name == "memory_read_image":
                metadata, payload = self.round_context.store.get_image(arguments["image_id"])
                return native_result({"ok": True, **metadata}, image=payload)
            if name == "memory_overview":
                return native_result({"ok": True, **self.round_context.store.overview()})
            return native_result({"ok": True, "view": arguments.get("view"), "source": name})


@unittest.skipIf(autonomous is None, "Agents SDK/MCP dependencies are unavailable in this environment")
class AutonomousRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.store = MemoryStore(Path(self.temporary.name) / "memory", "runtime_test")
        self.addCleanup(self.store.close)
        self.state = autonomous.RoundContext(cycle=1, goal="前往门口", store=self.store,
                                             own_prompt="当前轮原始任务提示词", deadline=math.inf)
        self.server = LocalGuardedServer()
        self.server.bind(self.state)
        # Even an unanticipated unknown-step path must never reach a real bridge.
        blocker = patch.object(autonomous, "bridge_request", side_effect=AssertionError("real bridge access forbidden"))
        self.bridge = blocker.start()
        self.addCleanup(blocker.stop)

    def authorize(self, *calls):
        self.state.authorize([{"type": "function_call", "name": name, "arguments": json.dumps(arguments),
                               "call_id": f"unit_{len(self.state.batch_calls)}_{index}"}
                              for index, (name, arguments) in enumerate(calls)])

    async def sdk_run(self, outputs, *, checkpoint=None):
        model = ScriptedModel(outputs, checkpoint=checkpoint)
        agent = Agent(name="Offline autonomous navigator", model=model,
                      instructions=lambda context, _agent: self.state.own_prompt + "\n" + context.context.budget_text(),
                      model_settings=ModelSettings(parallel_tool_calls=True), mcp_servers=[self.server],
                      tool_use_behavior=autonomous.terminal_output)
        result = await Runner.run(agent, [{"role": "user", "content": "当前轮用户输入原文"}],
                                  context=self.state, hooks=autonomous.NavigationHooks(), max_turns=10,
                                  run_config=RunConfig(tracing_disabled=True))
        return model, result

    async def test_real_runner_direct_accepted_step_ends_without_another_model_request(self):
        original_reason = "公开决策原文\n" + "详细描述与空白  " * 3000
        message = ResponseOutputMessage(id="msg_public", type="message", role="assistant", status="completed",
                                        content=[ResponseOutputText(type="output_text", text=original_reason, annotations=[])])
        model, result = await self.sdk_run([[message, function_call("step", STEP_ARGS, "direct")]])
        self.assertEqual(len(model.requests), 1)
        self.assertEqual(self.state.batches_used, 0)
        self.assertEqual([name for name, _ in self.server.backend_calls], ["step"])
        self.assertEqual(self.state.terminal_result["kind"], "step")
        self.assertIsNotNone(self.state.final_record_id)
        self.assertEqual(json.loads(result.final_output)["kind"], "step")
        requests = self.store.list_records(kind="model_request")["records"]
        responses = self.store.list_records(kind="model_response")["records"]
        self.assertEqual((len(requests), len(responses)), (1, 1))
        saved_request = self.store.get_record(requests[0]["record_id"])["content"]
        saved_response = self.store.get_record(responses[0]["record_id"])["content"]
        self.assertIn("当前轮用户输入原文", json.dumps(saved_request, ensure_ascii=False))
        self.assertIn(original_reason, [item.get("content", [{}])[0].get("text") for item in saved_response["output"] if item["type"] == "message"])
        self.assertFalse(any(item["name"] == "observe_phone_image" for item in self.state.batch_calls))
        self.bridge.assert_not_called()

    async def test_default_four_requests_reserve_last_for_terminal_decision(self):
        self.assertEqual(self.state.batch_limit, 4)
        self.assertEqual(self.state.model_limit, 4)
        model, _ = await self.sdk_run([
            [function_call("observe_phone_image", {"view": "first"}, "batch1a"),
             function_call("observe_realsense_color", {}, "batch1b")],
            [function_call("memory_overview", {}, "batch2")],
            [function_call("observe_phone_image", {"view": "third"}, "batch3")],
            [function_call("step", STEP_ARGS, "final_fourth")],
        ])
        self.assertEqual(len(model.requests), 4)
        self.assertEqual(self.state.model_requests, 4)
        self.assertEqual(self.state.batches_used, 3)
        for request in model.requests[:3]:
            self.assertIn("observe_phone_image", request["tools"])
            self.assertIn("memory_overview", request["tools"])
        self.assertEqual(model.requests[-1]["tools"], {"step", "finish_navigation", "answer_user"})
        self.assertEqual([call["batch"] for call in self.state.batch_calls], [1, 1, 2, 3, None])
        self.assertEqual([call["model_request"] for call in self.state.batch_calls], [1, 1, 2, 3, 4])
        self.assertEqual(len(self.server.backend_calls), 5)
        self.assertEqual(self.state.terminal_result["kind"], "step")
        self.bridge.assert_not_called()

    async def test_four_information_batches_have_independent_limit_when_model_budget_is_larger(self):
        # Isolate the information cap from the default reserved final decision.
        self.state.model_limit = 6
        model, _ = await self.sdk_run([
            [function_call("observe_phone_image", {"view": "first"}, "batch1a"),
             function_call("observe_realsense_color", {}, "batch1b")],
            [function_call("memory_overview", {}, "batch2_memory")],
            [function_call("observe_phone_image", {"view": "third"}, "batch3")],
            [function_call("memory_overview", {}, "batch4_memory")],
            [function_call("step", STEP_ARGS, "after4")],
        ])
        self.assertEqual(self.state.batch_limit, 4)
        self.assertEqual(len(model.requests), 5)
        self.assertEqual(self.state.batches_used, 4)
        for request in model.requests[:4]:
            self.assertIn("observe_phone_image", request["tools"])
        self.assertEqual(model.requests[-1]["tools"], {"step", "finish_navigation", "answer_user"})
        self.assertIn("4批获取信息额度已用尽", model.requests[-1]["system_prompt"])
        self.assertEqual([call["batch"] for call in self.state.batch_calls], [1, 1, 2, 3, 4, None])
        self.bridge.assert_not_called()

    async def test_failed_read_still_leaves_only_three_batches_before_fourth_final_request(self):
        self.server.responses["observe_phone_image"] = native_result({"ok": False, "error": "camera_unavailable"})
        model, _ = await self.sdk_run([
            [function_call("observe_phone_image", {}, "failed_read")],
            [function_call("memory_overview", {}, "read2")],
            [function_call("observe_realsense_color", {}, "read3")],
            [function_call("answer_user", ANSWER_ARGS, "final_answer")],
        ])
        self.assertEqual(len(model.requests), 4)
        self.assertEqual(self.state.batches_used, 3)
        self.assertEqual(self.state.model_requests, 4)
        self.assertEqual(model.requests[-1]["tools"], {"step", "finish_navigation", "answer_user"})
        self.assertEqual(self.state.terminal_result["kind"], "answer")

    async def test_fifth_model_request_is_blocked_before_provider_call(self):
        self.state.model_requests = 4
        model = ScriptedModel([[function_call("answer_user", ANSWER_ARGS, "forbidden5")]])
        agent = Agent(name="Offline hard request cap", model=model,
                      mcp_servers=[self.server], tool_use_behavior=autonomous.terminal_output)
        with self.assertRaises(RuntimeError):
            await Runner.run(agent, "No fifth request", context=self.state,
                             hooks=autonomous.NavigationHooks(), max_turns=10,
                             run_config=RunConfig(tracing_disabled=True))
        self.assertEqual(model.requests, [])
        self.assertEqual(self.server.backend_calls, [])
        self.assertEqual(self.state.model_requests, 4)

    async def test_fourth_response_cannot_dispatch_an_extra_information_batch(self):
        self.state.model_requests = 4
        self.state.batches_used = 3
        self.authorize(("observe_phone_image", {"view": "forbidden-final-read"}))
        result = await self.server.call_tool("observe_phone_image", {"view": "forbidden-final-read"})
        self.assertEqual(autonomous.payload(result)["error"], "final_decision_required")
        self.assertEqual(self.state.batches_used, 3)
        self.assertEqual(self.server.backend_calls, [])

    async def test_each_request_retains_catalogue_and_can_read_earlier_raw_memory_directly(self):
        from agent_harness.autonomous_prompt import NAV_INSTRUCTIONS
        from agent_harness.navigation_manual import section

        earlier = "EARLIER_OBSERVATION_NOT_AUTOMATICALLY_IN_CONTEXT\n原始空白  保留。"
        record_id = self.store.add_record("tool_result", earlier, cycle=1, source="observe_phone_image")
        self.state, inputs = autonomous.initial_context(
            "比较之前的观察后回答", 4, self.store, "第3轮新增提示词原文", ["第2轮结果", "第3轮结果"])
        self.server.bind(self.state)
        model = ScriptedModel([
            [function_call("memory_read", {"record_id": record_id, "offset": 0, "limit": 300}, "earlier")],
            [function_call("answer_user", ANSWER_ARGS, "answer")],
        ])
        agent = Agent(name="Offline memory guidance", model=model,
                      instructions=lambda context, _: NAV_INSTRUCTIONS + "\n" + context.context.budget_text(),
                      model_settings=ModelSettings(parallel_tool_calls=True), mcp_servers=[self.server],
                      tool_use_behavior=autonomous.terminal_output)
        await Runner.run(agent, inputs, context=self.state, hooks=autonomous.NavigationHooks(), max_turns=10,
                         run_config=RunConfig(tracing_disabled=True))

        self.assertEqual(len(model.requests), 2)
        self.assertEqual([name for name, _ in self.server.backend_calls], ["memory_read", "answer_user"])
        self.assertEqual(self.state.batches_used, 1)
        self.assertNotIn(earlier.splitlines()[0], json.dumps(model.requests[0]["input"], ensure_ascii=False))
        pages = [autonomous.payload(item.get("output")) for item in model.requests[1]["input"]
                 if isinstance(item, dict) and item.get("type") == "function_call_output"]
        self.assertIn(earlier, [page.get("text") for page in pages])
        for request in model.requests:
            text = json.dumps(request["input"], ensure_ascii=False)
            self.assertIn(record_id, text)
            self.assertIn("当前任务记忆目录", text)
            self.assertIn("次推理（含本次）", request["system_prompt"])
            self.assertIn(section("参考与归档"), request["system_prompt"])
            self.assertIn("memory_read", request["tools"])
        saved = self.store.get_record(record_id)["content"]
        self.assertEqual(saved, earlier)
        self.bridge.assert_not_called()

    async def test_real_runner_mixed_and_double_step_batches_have_no_backend_side_effects(self):
        def checkpoint(request_number):
            if request_number in (2, 3):
                self.assertEqual(self.server.backend_calls, [])
                self.assertEqual(self.state.batches_used, 0)

        model, _ = await self.sdk_run([
            [function_call("step", STEP_ARGS, "mixed_step"),
             function_call("observe_phone_image", {"view": "mixed"}, "mixed_image")],
            [function_call("step", STEP_ARGS, "double_a"), function_call("step", STEP_ARGS, "double_b")],
            [function_call("finish_navigation", FINISH_ARGS, "done")],
        ], checkpoint=checkpoint)
        self.assertEqual(len(model.requests), 3)
        self.assertEqual([name for name, _ in self.server.backend_calls], ["finish_navigation"])
        self.assertEqual(self.state.terminal_result["kind"], "finish")
        self.assertEqual([call["dispatch_error"] for call in self.state.batch_calls[:4]], ["mixed_action_batch"] * 4)
        self.bridge.assert_not_called()

    async def test_fifth_batch_is_hard_rejected_before_backend_dispatch(self):
        self.state.model_limit = 6
        for number in range(4):
            self.authorize(("observe_phone_image", {"view": str(number)}))
            await self.server.call_tool("observe_phone_image", {"view": str(number)})
        before = list(self.server.backend_calls)
        self.authorize(("observe_phone_image", {"view": "forbidden-fifth"}))
        result = await self.server.call_tool("observe_phone_image", {"view": "forbidden-fifth"})
        self.assertEqual(autonomous.payload(result)["error"], "observation_budget_exhausted")
        self.assertEqual(self.server.backend_calls, before)
        self.assertEqual(self.state.batches_used, 4)

    async def test_budget_reminder_and_rejection_use_the_context_limit(self):
        self.state.batch_limit = 2
        self.assertIn("0/2", self.state.budget_text())
        for _ in range(2):
            self.authorize(("memory_overview", {}))
            await self.server.call_tool("memory_overview", {})
        self.assertIn("本轮2批获取信息额度已用尽", self.state.budget_text())
        before = list(self.server.backend_calls)
        self.authorize(("observe_phone_image", {"view": "forbidden-third-custom-limit"}))
        result = await self.server.call_tool("observe_phone_image", {"view": "forbidden-third-custom-limit"})
        data = autonomous.payload(result)
        self.assertEqual(data["error"], "observation_budget_exhausted")
        self.assertIn("本轮2批获取信息额度已用尽", data["message"])
        self.assertEqual(self.server.backend_calls, before)

    async def test_budget_reports_live_state_without_repeating_navigation_rules(self):
        self.state.motion_backend = "lidar"
        self.state.model_limit = 5
        self.state.model_requests = 4
        self.state.transient_failures = 1
        text = self.state.budget_text()
        self.assertIn("剩余 2 次推理", text)
        self.assertIn("后端=lidar", text)
        self.assertIn("最后一次推理=否", text)
        self.assertIn("可获取信息=是", text)
        self.state.model_requests += 1
        final = self.state.budget_text()
        self.assertIn("剩余 1 次推理", final)
        self.assertIn("最后一次推理=是", final)
        self.assertIn("可获取信息=否", final)
        for reminder in (text, final, autonomous.exploration_hint(2, "lidar")):
            self.assertNotIn("当前信息足以", reminder)
            self.assertNotIn("立即调用", reminder)
            self.assertLess(len(reminder), 160)

    async def test_failed_information_still_consumes_its_batch(self):
        self.server.responses["observe_phone_image"] = native_result({"ok": False, "error": "camera_unavailable"})
        self.authorize(("observe_phone_image", {"view": "missing"}))
        await self.server.call_tool("observe_phone_image", {"view": "missing"})
        self.assertEqual(self.state.batches_used, 1)
        self.assertIsNone(self.state.terminal_result)

    async def test_rejected_step_does_not_reset_the_used_information_budget(self):
        self.authorize(("observe_phone_image", {"view": "before"}))
        await self.server.call_tool("observe_phone_image", {"view": "before"})
        self.server.responses["step"] = native_result({"ok": False, "accepted": False, "error": "phone_stale"})
        self.authorize(("step", STEP_ARGS))
        await self.server.call_tool("step", STEP_ARGS)
        self.assertEqual(self.state.batches_used, 1)
        self.assertIsNone(self.state.terminal_result)
        self.authorize(("observe_phone_image", {"view": "after"}))
        await self.server.call_tool("observe_phone_image", {"view": "after"})
        self.assertEqual(self.state.batches_used, 2)
        self.bridge.assert_not_called()

    async def test_unknown_step_queries_status_once_and_never_resends_the_command(self):
        self.server.responses["step"] = native_result({"ok": False, "accepted": False, "error": "bridge_unavailable"})
        with patch.object(autonomous, "bridge_request", return_value={"ok": True, "active": True, "seq": 17}) as status:
            self.authorize(("step", STEP_ARGS))
            await self.server.call_tool("step", STEP_ARGS)
        status.assert_called_once_with({"op": "status"})
        self.assertEqual([name for name, _ in self.server.backend_calls], ["step"])
        self.assertEqual(self.state.terminal_result["kind"], "error")
        receipt = self.state.terminal_result["receipt"]
        self.assertTrue(receipt["command_outcome_unknown"])
        self.assertEqual(receipt["reconciliation"]["seq"], 17)
        self.assertTrue(autonomous.terminal_output(SimpleNamespace(context=self.state), []).is_final_output)

    async def test_step_transport_exception_also_reconciles_without_resend(self):
        self.server.responses["step"] = TimeoutError("offline simulated lost receipt")
        with patch.object(autonomous, "bridge_request", return_value={"ok": False, "error": "offline_status"}) as status:
            self.authorize(("step", STEP_ARGS))
            await self.server.call_tool("step", STEP_ARGS)
        status.assert_called_once_with({"op": "status"})
        self.assertEqual(len(self.server.backend_calls), 1)
        self.assertTrue(self.state.terminal_result["receipt"]["command_outcome_unknown"])

    async def test_memory_read_consumes_budget_and_archives_a_source_reference_not_an_expanded_copy(self):
        original = "UNIQUE_ORIGINAL_PAGE_TEXT " * 1000
        record_id = self.store.add_record("model_response", original, cycle=0)
        args = {"record_id": record_id, "offset": 5, "limit": 200}
        self.authorize(("memory_read", args))
        result = await self.server.call_tool("memory_read", args)
        self.assertEqual(autonomous.payload(result)["text"], original[5:205])
        self.assertEqual(self.state.batches_used, 1)
        access = self.store.get_record(self.state.batch_calls[-1]["result_record_id"])
        self.assertEqual(access["kind"], "memory_access")
        self.assertEqual(access["refs"], [record_id])
        self.assertEqual(access["content"]["text_reference"], {"record_id": record_id, "offset": 5, "length": 200})
        self.assertNotIn("UNIQUE_ORIGINAL_PAGE_TEXT", json.dumps(access))

    async def test_memory_image_read_references_existing_image_instead_of_duplicating_it(self):
        encoded = base64.b64encode(b"original camera bytes").decode("ascii")
        record_id = self.store.add_record("tool_result", {"type": "image", "data": encoded, "mimeType": "image/jpeg"},
                                          cycle=0, source="observe_phone_image")
        image_id = self.store.get_record(record_id)["image_ids"][0]
        self.authorize(("memory_read_image", {"image_id": image_id}))
        await self.server.call_tool("memory_read_image", {"image_id": image_id})
        access = self.store.get_record(self.state.batch_calls[-1]["result_record_id"])
        self.assertEqual(access["refs"], [image_id])
        self.assertEqual(access["image_ids"], [])
        self.assertEqual(self.store.overview()["counts"]["images"], 1)
        self.assertEqual(self.state.batches_used, 1)

    async def test_model_hooks_archive_public_raw_content_but_no_hidden_reasoning(self):
        hidden = "HIDDEN_REASONING_MUST_NOT_BE_STORED"
        public = "公开摘要原文" * 1000
        hooks = autonomous.NavigationHooks()
        wrapper = SimpleNamespace(context=self.state)
        agent = SimpleNamespace(model="offline", model_settings=SimpleNamespace(to_json_dict=lambda: {"temperature": 0}))
        await hooks.on_llm_start(wrapper, agent, "系统提示词原文", [{"role": "user", "content": "本轮输入原文"}])
        await hooks.on_llm_end(wrapper, agent, SimpleNamespace(output=[
            {"type": "reasoning", "encrypted_content": hidden, "content": hidden,
             "summary": [{"type": "summary_text", "text": public}]},
        ], usage={"output_tokens": 5}, response_id="offline_response"))
        saved_request = self.store.get_record(self.state.prompt_record_ids[-1])["content"]
        saved_response = self.store.get_record(self.state.model_record_ids[-1])["content"]
        self.assertEqual(saved_request["system_prompt"], "系统提示词原文")
        self.assertEqual(saved_response["output"][0]["summary"][0]["text"], public)
        self.assertNotIn(hidden, json.dumps(saved_response))


if __name__ == "__main__":
    unittest.main()
