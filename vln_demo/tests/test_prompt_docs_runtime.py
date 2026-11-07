"""Real SDK, fake tools: one manual is shared without repeated tool notes."""
import json
import math
from pathlib import Path
from contextlib import ExitStack
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import test_autonomous_runtime as support
from agent_harness.memory_store import MemoryStore
from agent_harness.navigation_manual import read_manual
from agent_harness.prompt_library import ManualContext

if support.autonomous is not None:
    from agent_harness.image_context import filter_model_input
    from agent_harness import agent as app

    class OfflineServer(support.LocalGuardedServer):
        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            pass


@unittest.skipIf(support.autonomous is None, "Agents SDK is unavailable")
class PromptDocsRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.store = MemoryStore(Path(temporary.name) / "memory", "manual_runtime")
        self.addCleanup(self.store.close)
        self.manuals = ManualContext()
        self.state = support.autonomous.RoundContext(
            1, "看看前方", self.store, "当前任务", math.inf, manuals=self.manuals)
        self.server = OfflineServer()
        self.server.bind(self.state)
        blocker = patch.object(support.autonomous, "bridge_request", side_effect=AssertionError("real bridge forbidden"))
        blocker.start()
        self.addCleanup(blocker.stop)

    async def run_model(self, outputs):
        model = support.ScriptedModel(outputs)
        agent = support.Agent(name="Offline manual navigator", model=model,
                              instructions=self.manuals.library.base_instructions("direct"),
                              mcp_servers=[self.server],
                              tool_use_behavior=support.autonomous.terminal_output)
        await support.Runner.run(agent, "看看前方", context=self.state,
                                 hooks=support.autonomous.NavigationHooks(),
                                 run_config=support.RunConfig(tracing_disabled=True,
                                                              call_model_input_filter=filter_model_input))
        return model

    def assert_shared_manual(self, model):
        for request in model.requests:
            self.assertEqual(request["system_prompt"].count(read_manual()), 1)
            self.assertNotIn("_astra_tool_manual", str(request["input"]))
        self.assertEqual(self.manuals.render(), ("", {}))

    async def test_full_manual_is_available_before_first_call_without_preparation_request(self):
        model = await self.run_model([
            [support.function_call("observe_phone_image", {}, 1)],
            [support.function_call("answer_user", {"answer": "看到了前方"}, 2)],
        ])
        self.assert_shared_manual(model)
        self.assertEqual(len(model.requests), 2)
        self.assertEqual([name for name, _ in self.server.backend_calls], ["observe_phone_image", "answer_user"])
        self.assertEqual(self.state.batches_used, 1)
        self.assertEqual(self.state.terminal_result["kind"], "answer")
        # Tool schemas remain available independently of the shared manual.
        self.assertEqual(model.requests[0]["tools"], model.requests[1]["tools"])
        self.assertIn("observe_phone_image", model.requests[1]["tools"])
        self.assertIn("observe_realsense_color", model.requests[1]["tools"])
        self.assertEqual(self.state.tool_schemas["observe_phone_image"]["description"],
                         self.manuals.library.short_description("observe_phone_image"))
        self.assertIn("view", self.state.tool_schemas["observe_phone_image"]["inputSchema"]["properties"])
        record = self.store.list_records(kind="tool_result", source="observe_phone_image")["records"][0]
        archived = self.store.get_record(record["record_id"])["content"]
        manuals = [json.loads(block["text"]) for block in archived["content"]
                   if block.get("type") == "text" and block.get("text", "").startswith("{")]
        self.assertFalse(any(block.get("type") == "tool_manual" for block in manuals))

    async def test_repeated_use_does_not_accumulate_duplicate_manual_bodies(self):
        model = await self.run_model([
            [support.function_call("observe_phone_image", {}, 1)],
            [support.function_call("observe_phone_image", {}, 2)],
            [support.function_call("answer_user", {"answer": "完成观察"}, 3)],
        ])
        self.assert_shared_manual(model)
        self.assertEqual(len(model.requests), 3)
        self.assertEqual(self.state.batches_used, 2)

    async def test_accepted_motion_ends_immediately_and_next_round_reuses_same_manual(self):
        model = await self.run_model([[support.function_call("step", support.STEP_ARGS, 1)]])
        self.assertEqual(len(model.requests), 1)
        self.assertEqual(self.state.terminal_result["kind"], "step")
        self.assertEqual(self.state.batches_used, 0)
        self.assertEqual(self.server.backend_calls, [("step", support.STEP_ARGS)])
        self.assert_shared_manual(model)
        self.state = support.autonomous.RoundContext(
            2, "继续任务", self.store, "新一轮任务", math.inf, manuals=self.manuals)
        self.server.bind(self.state)
        next_model = await self.run_model([[support.function_call("answer_user", {"answer": "回答"}, 2)]])
        self.assertEqual(len(next_model.requests), 1)
        self.assert_shared_manual(next_model)

    async def test_different_operations_do_not_append_tool_notes(self):
        model = await self.run_model([
            [support.function_call("observe_phone_image", {}, 1)],
            [support.function_call("observe_realsense_color", {}, 2)],
            [support.function_call("answer_user", {"answer": "完成观察"}, 3)],
        ])
        self.assert_shared_manual(model)
        self.assertEqual(len(model.requests), 3)
        self.assertNotIn("_astra_tool_manual", str(model.requests[2]["input"]))

    async def test_parallel_memory_tools_share_manual_and_one_information_batch(self):
        record_id = self.store.add_record("fixture", "原文内容", cycle=1, source="test")
        model = await self.run_model([
            [support.function_call("memory_overview", {}, 1),
             support.function_call("memory_read", {"record_id": record_id}, 2)],
            [support.function_call("answer_user", {"answer": "已读取"}, 3)],
        ])
        self.assert_shared_manual(model)
        self.assertEqual(self.state.batches_used, 1)
        self.assertEqual(len(model.requests), 2)

    async def test_failed_sensor_result_preserves_error_without_extra_notes(self):
        self.server.responses["observe_phone_image"] = support.native_result({"ok": False, "error": "stale"})
        model = await self.run_model([
            [support.function_call("observe_phone_image", {}, 1)],
            [support.function_call("answer_user", {"answer": "当前画面过期"}, 2)],
        ])
        self.assert_shared_manual(model)
        self.assertIn("stale", str(model.requests[1]["input"]))
        record = self.store.list_records(kind="tool_result", source="observe_phone_image")["records"][0]
        archived = self.store.get_record(record["record_id"])["content"]
        self.assertTrue(archived["isError"])
        self.assertEqual([name for name, _ in self.server.backend_calls], ["observe_phone_image", "answer_user"])

    async def test_rejected_mixed_batch_does_not_execute_or_load_its_manuals(self):
        await self.run_model([
            [support.function_call("step", support.STEP_ARGS, 1),
             support.function_call("observe_phone_image", {}, 2)],
            [support.function_call("answer_user", {"answer": "不执行混批"}, 3)],
        ])
        self.assertEqual([name for name, _ in self.server.backend_calls], ["answer_user"])
        self.assertEqual(self.manuals.render(), ("", {}))
        self.assertEqual(self.state.batches_used, 0)

    async def test_program_archives_and_delivers_same_single_manual(self):
        model = support.ScriptedModel([
            [support.function_call("observe_phone_image", {}, 1)],
            [support.function_call("answer_user", {"answer": "完成"}, 2)],
        ])
        sensor, memory = OfflineServer(), OfflineServer()
        sensor.catalogue, memory.catalogue = [], []
        settings = SimpleNamespace(prompt_docs_enabled=True, motion_backend="direct", model=model,
                                   service_tier=None, reasoning_effort=None, vln_max_cycles=2, vln_max_seconds=30)
        with tempfile.TemporaryDirectory() as directory, ExitStack() as stack:
            for manager in [patch.object(app, "_require_api_key", lambda: None),
                            patch.object(app, "Settings", lambda: settings),
                            patch.object(app, "_sensor_server", lambda *a, **k: sensor),
                            patch.object(app, "_step_server", lambda: self.server),
                            patch.object(app, "_memory_server", lambda _: memory),
                            patch.object(app, "release_stick", side_effect=AssertionError("no motion cleanup expected")),
                            patch.dict("os.environ", {"VLN_TRACE_RUN_DIR": directory})]:
                stack.enter_context(manager)
            self.assertEqual(await app.run_task("看看前方"), "完成")
            path = next(Path(directory).glob("memory/task_*"))
            saved = MemoryStore.open_readonly(path, path.name)
            try:
                metadata = saved.list_records(kind="global_prompt")["records"][0]
                global_prompt = saved.get_record(metadata["record_id"])["content"]
                self.assertEqual(global_prompt, self.manuals.library.base_instructions("direct"))
            finally:
                saved.close()
        self.assertEqual(len(model.requests), 2)
        self.assert_shared_manual(model)


if __name__ == "__main__":
    unittest.main()
