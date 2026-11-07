"""Provider-wire reasoning continuity using synthetic data and no network.

Unlike a fake SDK Model, this exercises OpenAIResponsesModel, AsyncOpenAI,
the application's hooks/input filter, and the actual serialized HTTP body.
Only the transport and local MCP backends are fake. Nothing here reads real
provider output, credentials, camera data, or a robot bridge.
"""
import importlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from agent_harness.memory_store import MemoryStore
from agent_harness.navigation_manual import read_manual
import test_autonomous_runtime as support

try:
    from agents.models.openai_responses import OpenAIResponsesModel
    from openai import AsyncOpenAI
    from openai import _base_client
    from openai.types.shared import Reasoning
    from agent_harness.image_context import filter_model_input, IMAGE_CONTEXT_INSTRUCTIONS
except ModuleNotFoundError as exc:
    if exc.name not in {"agents", "openai", "mcp"}:
        raise
    OpenAIResponsesModel = None


SENTINEL = "synthetic reasoning sentinel; never real model reasoning"
PUBLIC_TEXT = "Synthetic public reply; no terminal tool has been selected."


def _http_module():
    """Use the HTTP package used by this installed OpenAI SDK (httpx/httpx2).

    Some SDK builds use httpx2 under the httpx name. Constructing that SDK's
    own AsyncClient avoids mixing classes from incompatible HTTP packages.
    """
    for attribute in ("httpx", "httpx2"):
        module = getattr(_base_client, attribute, None)
        if module is not None and hasattr(module, "AsyncClient"):
            return module
    # Fallback for SDK versions that do not expose their module-level alias.
    for name in ("httpx", "httpx2"):
        try:
            return importlib.import_module(name)
        except ModuleNotFoundError:
            pass
    raise unittest.SkipTest("The OpenAI SDK HTTP transport dependency is unavailable")


def _reasoning():
    return {"id": "rs_synthetic", "type": "reasoning", "summary": [],
            "content": [{"type": "reasoning_text", "text": SENTINEL}]}


def _call(name, arguments, call_id):
    return {"id": "fc_" + call_id, "type": "function_call", "status": "completed",
            "name": name, "arguments": json.dumps(arguments), "call_id": call_id}


def _message():
    return {"id": "msg_synthetic", "type": "message", "status": "completed", "role": "assistant",
            "content": [{"type": "output_text", "text": PUBLIC_TEXT, "annotations": []}]}


def _response(output, number):
    return {"id": "resp_offline_" + str(number), "object": "response", "created_at": 0,
            "status": "completed", "error": None, "incomplete_details": None,
            "instructions": None, "metadata": {}, "model": "deepseek-flash", "output": output,
            "parallel_tool_calls": True, "previous_response_id": None, "store": False,
            "reasoning": {"effort": "max", "summary": None},
            "temperature": 1.0, "top_p": 1.0, "tool_choice": "auto", "tools": [],
            "text": {"format": {"type": "text"}},
            "usage": {"input_tokens": 10, "input_tokens_details": {"cached_tokens": 0},
                      "output_tokens": 5, "output_tokens_details": {"reasoning_tokens": 2},
                      "total_tokens": 15}}


@unittest.skipIf(support.autonomous is None or OpenAIResponsesModel is None,
                 "Agents SDK/OpenAI/MCP dependencies unavailable")
class ReasoningProviderWireTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.store = MemoryStore(Path(temporary.name) / "task", "synthetic_reasoning_wire")
        self.addCleanup(self.store.close)
        self.state, self.inputs = support.autonomous.initial_context(
            "Synthetic task; answer without moving any hardware.", 1, self.store, None, [])
        self.server = support.LocalGuardedServer()
        self.server.bind(self.state)
        self.bridge = self.enterContext(patch.object(support.autonomous, "bridge_request",
            side_effect=AssertionError("A provider-wire test must never contact a robot bridge")))
        self.requests = []

    async def make_agent(self, outputs):
        http = _http_module()
        queued = list(outputs)

        async def handler(request):
            # No real network transport exists, even for an unexpected request.
            self.assertEqual(request.url.host, "deepseek-wire.invalid")
            self.assertTrue(request.url.path.endswith("/responses"))
            body = json.loads(request.content.decode("utf-8"))
            self.requests.append(body)
            self.assertTrue(queued, "An extra provider request was made after the scripted terminal result")
            return http.Response(200, json=_response(queued.pop(0), len(self.requests)), request=request)

        if hasattr(http, "MockTransport"):
            transport = http.MockTransport(handler)
        else:
            # httpx2 builds without MockTransport still expose this transport
            # interface. Its only implementation here is the in-memory handler.
            class OfflineTransport(http.AsyncBaseTransport):
                async def handle_async_request(self, request):
                    return await handler(request)
            transport = OfflineTransport()
        http_client = http.AsyncClient(transport=transport)
        self.addAsyncCleanup(http_client.aclose)
        client = AsyncOpenAI(api_key="offline-placeholder-not-a-credential",
            base_url="https://deepseek-wire.invalid", http_client=http_client, max_retries=0)
        self.addAsyncCleanup(client.close)
        model = OpenAIResponsesModel(model="deepseek-flash", openai_client=client)
        return support.Agent(name="Synthetic provider-wire navigator", model=model,
            instructions=lambda context, _: read_manual() + "\n" + context.context.own_prompt + "\n" + context.context.budget_text(),
            model_settings=support.ModelSettings(parallel_tool_calls=True, tool_choice="auto",
                                                 reasoning=Reasoning(effort="max")),
            mcp_servers=[self.server], mcp_config={"convert_schemas_to_strict": False},
            tool_use_behavior=support.autonomous.terminal_output, reset_tool_choice=False)

    async def run_sdk(self, agent, inputs):
        return await support.Runner.run(agent, inputs, context=self.state,
            hooks=support.autonomous.NavigationHooks(), max_turns=self.state.model_limit - self.state.model_requests,
            run_config=support.RunConfig(tracing_disabled=True, call_model_input_filter=filter_model_input))

    def assert_reasoning_reaches_wire_but_not_archive(self, request):
        items = [item for item in request["input"] if item.get("type") == "reasoning"]
        self.assertEqual(len(items), 1)
        self.assertEqual(items[0]["content"], [{"type": "reasoning_text", "text": SENTINEL}])
        # Inspect only this temporary synthetic task, never any real trace.
        archived = "\n".join(row[0] for row in self.store._db.execute("SELECT content_json FROM records"))
        self.assertNotIn(SENTINEL, archived)
        self.bridge.assert_not_called()

    async def test_reasoning_and_call_id_survive_tool_continuation_on_actual_http_wire(self):
        agent = await self.make_agent([
            [_reasoning(), _call("memory_overview", {}, "call_synthetic_memory")],
            [_call("answer_user", {"answer": "Synthetic final answer."}, "call_synthetic_answer")],
        ])
        result = await self.run_sdk(agent, self.inputs)
        self.assertEqual(len(self.requests), 2)
        self.assert_reasoning_reaches_wire_but_not_archive(self.requests[1])
        calls = [item for item in self.requests[1]["input"] if item.get("type") == "function_call"]
        outputs = [item for item in self.requests[1]["input"] if item.get("type") == "function_call_output"]
        self.assertEqual([item["call_id"] for item in calls], ["call_synthetic_memory"])
        self.assertEqual([item["call_id"] for item in outputs], ["call_synthetic_memory"])
        self.assertEqual([name for name, _ in self.server.backend_calls], ["memory_overview", "answer_user"])
        self.assertEqual(self.state.batches_used, 1)
        self.assertEqual(self.state.model_requests, 2)
        self.assertEqual(self.state.terminal_result["kind"], "answer")
        self.assertEqual(json.loads(result.final_output)["kind"], "answer")
        for request in self.requests:
            self.assertEqual(request["tool_choice"], "auto")
            for tool in request["tools"]:
                self.assertIs(tool["strict"], False)
                self.assertNotIn("image_context", tool["parameters"].get("properties", {}))
                self.assertNotIn("image_context", tool["parameters"].get("required", []))

    async def test_shared_image_protocol_is_once_on_wire_while_schema_follows_visible_images(self):
        from test_phone_prefetch_navigation import picture
        self.server.responses['observe_phone_image'] = support.native_result(
            {'ok': True, 'fresh': True}, image=picture('orange'))
        agent = await self.make_agent([
            [_call('observe_phone_image', {}, 'wire_image')],
            [_call('memory_overview', {'image_context': {'summaries': [], 'reuse_image_ids': []}}, 'wire_drop')],
            [_call('answer_user', {'answer': 'Done'}, 'wire_end')],
        ])
        await self.run_sdk(agent, self.inputs)
        self.assertEqual(len(self.requests), 3)
        for request, has_images in zip(self.requests, (False, True, False)):
            for tool in request['tools']:
                self.assertEqual('image_context' in tool['parameters'].get('properties', {}), has_images)
                self.assertNotIn('image_context', tool['parameters'].get('required', []))
                if has_images:
                    metadata_schema = json.dumps(tool['parameters']['properties']['image_context'])
                    for removed in ('"description":', '"minLength":', '"uniqueItems":'):
                        self.assertNotIn(removed, metadata_schema)
            self.assertEqual(request['instructions'].count(read_manual()), 1)
            self.assertEqual(request['instructions'].count(IMAGE_CONTEXT_INSTRUCTIONS), int(has_images))

    async def test_reasoning_survives_plain_text_result_to_input_list_and_runner_reentry(self):
        agent = await self.make_agent([
            [_reasoning(), _message()],
            [_call("answer_user", {"answer": "Synthetic answer after protocol retry."}, "call_synthetic_retry")],
        ])
        first = await self.run_sdk(agent, self.inputs)
        self.assertEqual(first.final_output, PUBLIC_TEXT)
        self.assertIsNone(self.state.terminal_result)
        self.assertEqual((self.state.model_requests, self.state.batches_used), (1, 0))
        # Match run_task's same-context retry, rather than starting a new round.
        retry_inputs = first.to_input_list() + [{"role": "user", "content":
            "Select a terminal tool to complete the same synthetic round. " + self.state.budget_text()}]
        result = await self.run_sdk(agent, retry_inputs)
        self.assertEqual(len(self.requests), 2)
        self.assert_reasoning_reaches_wire_but_not_archive(self.requests[1])
        self.assertIn(PUBLIC_TEXT, json.dumps(self.requests[1]["input"]))
        self.assertEqual((self.state.cycle, self.state.model_requests, self.state.batches_used), (1, 2, 0))
        self.assertEqual([name for name, _ in self.server.backend_calls], ["answer_user"])
        self.assertEqual(self.state.terminal_result["kind"], "answer")
        self.assertEqual(json.loads(result.final_output)["kind"], "answer")


if __name__ == "__main__":
    unittest.main()
