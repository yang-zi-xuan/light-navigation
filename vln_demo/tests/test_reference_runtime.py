"""Reference descriptions/images use the real guarded SDK and read-only memory MCP."""
import base64
import copy
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness.memory_store import MemoryStore
from agent_harness.task_references import import_references
from agent_harness.vln_stick import accept_step
from test_phone_prefetch_navigation import picture
import test_autonomous_runtime as support


if support.autonomous is not None:
    from agent_harness import memory_mcp

    class ReferenceMemoryServer(support.LocalGuardedServer):
        async def _backend_call(self, name, arguments, meta=None):
            if name.startswith("memory_"):
                self.backend_calls.append((name, copy.deepcopy(arguments)))
                return await memory_mcp.call_tool(None, SimpleNamespace(name=name, arguments=arguments))
            return await super()._backend_call(name, arguments, meta)


@unittest.skipIf(support.autonomous is None, "Agents SDK/MCP dependencies unavailable")
class ReferenceRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.shared = self.root / "shared"
        image = self.shared / "images" / "目标参考.jpg"
        image.parent.mkdir(parents=True)
        self.original = picture("yellow")
        image.write_bytes(self.original)
        self.store = MemoryStore(self.root / "memory", "reference_runtime")
        self.addCleanup(self.store.close)
        request_id = self.store.add_record("user_request", {"prompt": "请寻找这张图里的门"}, source="user")
        self.references = import_references(self.store, [str(image)], request_id, shared_root=self.shared)
        self.assertEqual(len(self.references), 1)
        self.reference = self.references[0]
        self.description = "REFERENCE_DESCRIPTION_FULL_TEXT\n门牌为蓝色。\n" + "保留全部原文与空白  " * 1000
        self.reference.description_record_id = self.store.add_record(
            "reference_description", self.description, source="user_reference_summary",
            refs=[self.reference.image_record_id])
        self.reference.status = "ready"
        self.reader = MemoryStore.open_readonly(self.store.directory, self.store.task_id)
        self.addCleanup(self.reader.close)
        self.server = ReferenceMemoryServer()
        blocker = patch.object(support.autonomous, "bridge_request",
                               side_effect=AssertionError("Reference tests must never reach a robot bridge"))
        self.bridge = blocker.start()
        self.addCleanup(blocker.stop)

    @contextmanager
    def memory_context(self):
        with patch.dict(os.environ, {"VLN_MEMORY_DIR": str(self.store.directory),
                                     "VLN_MEMORY_TASK_ID": self.store.task_id}), \
                patch.object(memory_mcp, "_memory", self.reader):
            yield

    async def run_reference(self, outputs, *, model_limit=None):
        state, inputs = support.autonomous.initial_context(
            "请按参考图辨认目标", 1, self.store, None, [], references=self.references)
        state.deadline = math.inf
        if model_limit is not None:
            state.model_limit = model_limit
        self.server.bind(state)
        model = support.ScriptedModel(outputs)
        agent = support.Agent(name="Offline reference retrieval", model=model,
                              instructions=lambda context, _: context.context.own_prompt + "\n" + context.context.budget_text(),
                              model_settings=support.ModelSettings(parallel_tool_calls=True),
                              mcp_servers=[self.server], tool_use_behavior=support.autonomous.terminal_output)
        with self.memory_context():
            result = await support.Runner.run(agent, inputs, context=state, hooks=support.autonomous.NavigationHooks(),
                                              max_turns=10, run_config=support.RunConfig(tracing_disabled=True))
        return state, model, result

    def page_args(self):
        return {"record_id": self.reference.description_record_id, "offset": 0, "limit": 16000}

    def image_args(self):
        return {"image_id": self.reference.image_id}

    async def test_description_is_text_only_original_image_bytes_and_reference_role_are_preserved(self):
        with self.memory_context():
            text = await memory_mcp.call_tool(None, SimpleNamespace(name="memory_read", arguments=self.page_args()))
            image = await memory_mcp.call_tool(None, SimpleNamespace(name="memory_read_image", arguments=self.image_args()))
        self.assertEqual([part.type for part in text.content], ["text"])
        self.assertEqual(support.autonomous.payload(text)["text"], self.description)
        self.assertEqual([part.type for part in image.content], ["text", "image"])
        self.assertEqual(base64.b64decode(image.content[1].data), self.original)
        metadata = support.autonomous.payload(image)
        self.assertEqual(metadata["role"], "task_reference")
        self.assertFalse(metadata["fresh"])
        self.assertEqual(metadata["reference_id"], self.reference.reference_id)
        self.assertNotIn("age_ms", metadata)
        self.assertNotIn("stamp_ns", metadata)
        self.assertEqual(self.store.get_image(self.reference.image_id)[1], self.original)
        # Pure validation only: supplied target pictures cannot stand in for a
        # live phone/RealSense camera in a nonzero motion command.
        receipt = accept_step(0, .8, 0, 1, None, metadata, {"age_ms": 0})
        self.assertFalse(receipt["accepted"])
        self.assertEqual(receipt["error"], "phone_stale")
        self.bridge.assert_not_called()

    async def test_real_sdk_reads_description_and_original_in_two_information_batches(self):
        state, model, _ = await self.run_reference([
            [support.function_call("memory_read", self.page_args(), "reference_description")],
            [support.function_call("memory_read_image", self.image_args(), "reference_image")],
            [support.function_call("answer_user", support.ANSWER_ARGS, "reference_answer")],
        ])
        self.assertEqual(state.batches_used, 2)
        self.assertEqual(len(model.requests), 3)
        self.assertEqual([name for name, _ in self.server.backend_calls],
                         ["memory_read", "memory_read_image", "answer_user"])
        initial = json.dumps(model.requests[0]["input"], ensure_ascii=False)
        self.assertIn(self.reference.reference_id, initial)
        self.assertIn(self.reference.image_id, initial)
        self.assertIn(self.reference.description_record_id, initial)
        self.assertNotIn("REFERENCE_DESCRIPTION_FULL_TEXT", initial)
        self.assertNotIn("data:image", initial)
        self.assertNotIn("data:image", str(model.requests[1]["input"]))
        pages = [support.autonomous.payload(item.get("output")) for item in model.requests[1]["input"]
                 if isinstance(item, dict) and item.get("type") == "function_call_output"]
        self.assertIn(self.description, [page.get("text") for page in pages])
        encoded = "data:image/jpeg;base64," + base64.b64encode(self.original).decode("ascii")
        self.assertIn(encoded, str(model.requests[2]["input"]))
        self.assertFalse(state.step_dispatched)
        self.assertEqual(state.terminal_result["kind"], "answer")
        self.bridge.assert_not_called()

    async def test_four_reference_reads_exhaust_the_shared_budget_and_leave_only_terminal_tools(self):
        outputs = []
        for index in range(4):
            tool, args = ("memory_read_image", self.image_args()) if index % 2 else ("memory_read", self.page_args())
            outputs.append([support.function_call(tool, args, f"reference_batch_{index + 1}")])
        outputs.append([support.function_call("answer_user", support.ANSWER_ARGS, "answer_after_four")])
        state, model, _ = await self.run_reference(outputs, model_limit=6)
        self.assertEqual(state.batch_limit, 4)
        self.assertEqual(state.batches_used, 4)
        self.assertEqual(len(model.requests), 5)
        self.assertEqual([call["batch"] for call in state.batch_calls], [1, 2, 3, 4, None])
        self.assertEqual(model.requests[-1]["tools"], {"step", "finish_navigation", "answer_user"})
        self.assertFalse(state.step_dispatched)
        self.bridge.assert_not_called()

    async def test_fifth_reference_image_read_is_blocked_before_the_readonly_mcp(self):
        state, _ = support.autonomous.initial_context(
            "参考图预算", 1, self.store, None, [], references=self.references)
        self.server.bind(state)
        with self.memory_context():
            for index in range(4):
                state.authorize([support.function_call("memory_read", self.page_args(), f"read_{index}")])
                await self.server.call_tool("memory_read", self.page_args())
            before = list(self.server.backend_calls)
            state.authorize([support.function_call("memory_read_image", self.image_args(), "forbidden_fifth")])
            result = await self.server.call_tool("memory_read_image", self.image_args())
        self.assertEqual(support.autonomous.payload(result)["error"], "observation_budget_exhausted")
        self.assertEqual(self.server.backend_calls, before)
        self.assertEqual(state.batches_used, 4)
        self.bridge.assert_not_called()


if __name__ == "__main__":
    unittest.main()
