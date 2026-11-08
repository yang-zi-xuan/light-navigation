"""Additional SDK-level identity, stale-index and permissive-metadata boundaries."""
import base64
import json
import unittest
from pathlib import Path

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness.image_context import mark_image_request_failed
import test_autonomous_runtime as support
import test_image_context_runtime as visual_support
from test_image_context_runtime import annotation, summarized, image_bytes


@unittest.skipIf(support.autonomous is None, "Agents SDK/MCP dependencies unavailable")
class ImageContextPolicyTests(unittest.IsolatedAsyncioTestCase):
    setUp = visual_support.ImageContextRuntimeTests.setUp
    ids = visual_support.ImageContextRuntimeTests.ids
    run_sdk = visual_support.ImageContextRuntimeTests.run_sdk

    def archived_picture(self):
        record = self.store.add_record("tool_result", {"type": "image", "mimeType": "image/jpeg",
            "data": base64.b64encode(self.a).decode()}, source="observe_phone_image")
        return self.store.get_record(record)["image_ids"][0]

    async def test_optional_image_metadata_remains_optional_in_sdk_function_tools(self):
        from agents import Agent, RunContextWrapper
        from agents.mcp.util import MCPUtil
        from agents.models.openai_responses import Converter
        self.state.image_next_reuse_ids = ["schema_only_visible_image"]
        tools = await MCPUtil.get_function_tools(self.server, False, RunContextWrapper(self.state), Agent(name="Offline schema"))
        converted = Converter.convert_tools(tools, [])
        for tool, wire in zip(tools, converted.tools):
            self.assertFalse(tool.strict_json_schema)
            self.assertFalse(wire["strict"])
            self.assertIn("image_context", wire["parameters"]["properties"])
            self.assertNotIn("image_context", wire["parameters"].get("required", []))

    async def test_reference_index_uses_current_label_instead_of_immutable_round_snapshot(self):
        from agent_harness.task_references import import_references
        import math
        shared = self.store.directory.parent / "shared"
        (shared / "images").mkdir(parents=True)
        (shared / "images" / "door.jpg").write_bytes(self.a)
        refs = import_references(self.store, ["images/door.jpg"], "offline_user", shared_root=shared)
        aid = refs[0].image_id
        self.store.add_image_annotation(aid, "REFERENCE_OLD_LABEL", "REFERENCE_OLD_SUMMARY")
        self.state, self.inputs = support.autonomous.initial_context("寻找图中的门", 1, self.store, None, [], references=refs)
        self.state.deadline = math.inf
        self.server.bind(self.state)

        def script(number, request):
            if number == 1:
                self.assertIn("REFERENCE_OLD_LABEL", request["system_prompt"])
                return [support.function_call("memory_read_image", {"image_id": aid}, "read_reference")]
            if number == 2:
                self.assertEqual(image_bytes(request["input"]), [self.a])
                return [support.function_call("memory_overview", {"image_context": annotation([
                    summarized(aid, "REFERENCE_NEW_LABEL", "REFERENCE_NEW_SUMMARY")])}, "new_reference_summary")]
            text = request["system_prompt"] + json.dumps(request["input"], ensure_ascii=False)
            self.assertIn("REFERENCE_NEW_LABEL", text)
            self.assertNotIn("REFERENCE_OLD_LABEL", text)
            return [support.function_call("answer_user", support.ANSWER_ARGS, "answer")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 3)

    async def test_memory_tool_old_label_index_is_projected_but_original_tool_text_is_preserved(self):
        aid = self.archived_picture()
        old = self.store.add_image_annotation(aid, "STALE_INDEX_LABEL_V1", "STALE_INDEX_SUMMARY_V1")

        def script(number, request):
            if number == 1:
                return [support.function_call("memory_read_image", {"image_id": aid}, "read_v1")]
            if number == 2:
                self.assertEqual(image_bytes(request["input"]), [self.a])
                return [support.function_call("memory_overview", {"image_context": annotation([
                    summarized(aid, "CURRENT_INDEX_LABEL_V2", "CURRENT_INDEX_SUMMARY_V2")])}, "v2")]
            self.assertEqual(number, 3)
            text = request["system_prompt"] + json.dumps(request["input"], ensure_ascii=False)
            self.assertIn("CURRENT_INDEX_LABEL_V2", text)
            self.assertNotIn("STALE_INDEX_LABEL_V1", text)
            self.assertNotIn("STALE_INDEX_SUMMARY_V1", text)
            self.assertIn(old["record_id"], text)
            return [support.function_call("answer_user", support.ANSWER_ARGS, "answer")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 3)
        self.assertEqual(self.store.read_text(old["record_id"])["text"].count("STALE_INDEX_LABEL_V1"), 1)

    async def test_wrong_json_types_are_ignored_per_entry_without_blocking_valid_action(self):
        self.server.responses["observe_phone_image"] = support.native_result({"ok": True}, image=self.a)

        def script(number, request):
            if number == 1:
                return [support.function_call("observe_phone_image", {}, "capture")]
            self.assertEqual(number, 2)
            aid = self.ids("observe_phone_image")[0]
            metadata = annotation([summarized(aid, "VALID_LABEL", "VALID_SUMMARY")])
            metadata["summaries"].extend([{"image_id": [], "label": "bad", "summary": "bad"}, None,
                                          {"image_id": {}, "label": "bad", "summary": "bad"}])
            metadata["reuse_image_ids"] = [{}, [], None]
            return [support.function_call("step", {**support.STEP_ARGS, "image_context": metadata}, "go")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 2)
        self.assertEqual(self.state.terminal_result["kind"], "step")
        self.assertEqual(self.store.latest_image_annotation(self.ids("observe_phone_image")[0])["label"], "VALID_LABEL")

    async def test_model_request_archive_uses_explicit_ids_for_identical_frames(self):
        self.server.responses["observe_phone_image"] = [support.native_result({"ok": True}, image=self.a),
                                                        support.native_result({"ok": True}, image=self.a)]

        def script(number, request):
            if number <= 2:
                return [support.function_call("observe_phone_image", {}, "same_" + str(number))]
            return [support.function_call("answer_user", support.ANSWER_ARGS, "answer")]

        await self.run_sdk(script)
        requests = self.store.list_records(kind="model_request", limit=100)["records"]
        self.assertEqual(len(requests), 3)
        for record, visible in zip(requests, self.state.image_requests):
            self.assertEqual(record["image_ids"], [item["image_id"] for item in visible["images"]])
        self.assertNotEqual(requests[1]["image_ids"], requests[2]["image_ids"])

    async def test_failed_model_never_fabricates_annotation_and_failure_marking_is_idempotent(self):
        self.server.responses["observe_phone_image"] = support.native_result({"ok": True}, image=self.a)

        def script(number, request):
            if number == 1:
                return [support.function_call("observe_phone_image", {}, "before_failure")]
            raise RuntimeError("offline model failure")

        with self.assertRaises(RuntimeError):
            await self.run_sdk(script)
        aid = self.ids("observe_phone_image")[0]
        mark_image_request_failed(self.state, "RuntimeError")
        mark_image_request_failed(self.state, "RuntimeError")
        self.assertIsNone(self.store.latest_image_annotation(aid))
        self.assertEqual(self.state.image_requests[-1]["status"], "failed")
        self.assertEqual(len(self.store.list_records(kind="image_request_failed")["records"]), 1)
        self.assertEqual(self.store.get_image(aid)[1], self.a)
        self.assertEqual([name for name, _ in self.server.backend_calls], ["observe_phone_image"])


if __name__ == "__main__":
    unittest.main()
