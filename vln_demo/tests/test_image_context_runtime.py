"""Inspect actual SDK model inputs under the within-round image policy; no API."""
import base64
import copy
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness.memory_store import MemoryStore
from test_phone_prefetch_navigation import picture
import test_autonomous_runtime as support


if support.autonomous is not None:
    from agent_harness.image_context import IMAGE_CONTEXT_INSTRUCTIONS, filter_model_input


def image_bytes(value):
    """Find API image-content items, not image IDs or JSON text mentioning them."""
    found = []
    if isinstance(value, list):
        for item in value:
            found.extend(image_bytes(item))
    elif isinstance(value, dict):
        kind = value.get("type")
        if kind in {"input_image", "image"}:
            url = value.get("image_url")
            if isinstance(url, dict):
                url = url.get("url")
            if isinstance(url, str) and url.startswith("data:"):
                found.append(base64.b64decode(url.partition(",")[2]))
            elif kind == "image" and isinstance(value.get("data"), str):
                found.append(base64.b64decode(value["data"]))
        else:
            for child in value.values():
                if isinstance(child, (dict, list)):
                    found.extend(image_bytes(child))
    return found


def annotation(summaries=(), reuse=()):
    return {"summaries": [dict(item) for item in summaries], "reuse_image_ids": list(reuse)}


def summarized(image_id, label, summary):
    return {"image_id": image_id, "label": label, "summary": summary}


def request_text(request):
    return str(request.get("system_prompt") or "") + "\n" + str(request["input"])


def assert_api_items(test, inputs):
    call_ids = {item.get("call_id") for item in inputs if isinstance(item, dict) and item.get("type") == "function_call"}
    outputs = [item for item in inputs if isinstance(item, dict) and item.get("type") == "function_call_output"]
    for item in outputs:
        test.assertIn(item.get("call_id"), call_ids)
        test.assertIsInstance(item.get("output"), (str, list))
    def check(value):
        if isinstance(value, dict):
            test.assertNotEqual(value.get("type"), "memory_image_ref", "Archive-only refs cannot be sent as API content items")
            for child in value.values():
                if isinstance(child, (dict, list)):
                    check(child)
        elif isinstance(value, list):
            for child in value:
                check(child)
    check(inputs)


class DynamicImageModel(support.Model):
    def __init__(self, script):
        self.script, self.requests = script, []

    def __str__(self):
        return "offline-image-context-model"

    async def get_response(self, system_instructions, input, model_settings, tools, output_schema,
                           handoffs, tracing, **kwargs):
        self.requests.append({"input": copy.deepcopy(input), "system_prompt": system_instructions,
                              "tools": {tool.name for tool in tools}})
        output = self.script(len(self.requests), self.requests[-1])
        return support.ModelResponse(output=output, usage=support.Usage(), response_id=f"image_context_{len(self.requests)}")

    async def stream_response(self, *args, **kwargs):
        raise AssertionError("Offline tests do not stream")
        yield


@unittest.skipIf(support.autonomous is None, "Agents SDK/MCP dependencies unavailable")
class ImageContextRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.store = MemoryStore(Path(temporary.name) / "memory", "image_context_runtime")
        self.addCleanup(self.store.close)
        self.server = support.LocalGuardedServer()
        self.state, self.inputs = support.autonomous.initial_context("寻找敞开的门", 1, self.store, None, [])
        self.state.deadline = math.inf
        self.server.bind(self.state)
        self.server.catalogue.append(support.Tool(name="observe_phone_image_hd", description="Offline multi-image phone camera",
            inputSchema={"type": "object", "properties": {"pan_deg": {"type": "number"},
                "tilt_deg": {"type": "number"}, "resolution": {"type": "string", "enum": ["low", "hd", "both"]}},
                "required": ["pan_deg", "tilt_deg", "resolution"], "additionalProperties": False}))
        blocker = patch.object(support.autonomous, "bridge_request", side_effect=AssertionError("Real bridge access is forbidden"))
        self.bridge = blocker.start()
        self.addCleanup(blocker.stop)
        self.a, self.b, self.c = picture("red"), picture("green"), picture("blue")

    def ids(self, source):
        records = self.store.list_records(kind="tool_result", source=source, limit=100)["records"]
        return [image_id for record in records for image_id in record["image_ids"]]

    async def run_sdk(self, script):
        model = DynamicImageModel(script)
        agent = support.Agent(name="Offline image context", model=model,
                              instructions=lambda context, _: context.context.own_prompt + "\n" + context.context.budget_text(),
                              model_settings=support.ModelSettings(parallel_tool_calls=True), mcp_servers=[self.server],
                              tool_use_behavior=support.autonomous.terminal_output)
        result = await support.Runner.run(agent, self.inputs, context=self.state,
            hooks=support.autonomous.NavigationHooks(), max_turns=10,
            run_config=support.RunConfig(tracing_disabled=True, call_model_input_filter=filter_model_input))
        for request in model.requests:
            assert_api_items(self, request["input"])
        for _, arguments in self.server.backend_calls:
            self.assertNotIn("image_context", arguments)
        self.bridge.assert_not_called()
        return model, result

    def all_raw_text(self):
        return "\n".join(json.dumps(self.store.get_record(item["record_id"])["content"], ensure_ascii=False)
                         for item in self.store.list_records(limit=100)["records"])

    async def test_visible_tool_schemas_offer_optional_annotations_without_changing_backend_schema(self):
        for tool in await self.server.list_tools():
            schema = getattr(tool, "input_schema", None) or getattr(tool, "inputSchema", None)
            self.assertNotIn("image_context", schema.get("properties", {}))
        self.state.image_next_reuse_ids = ["schema_only_visible_image"]
        for tool in await self.server.list_tools():
            schema = getattr(tool, "input_schema", None) or getattr(tool, "inputSchema", None)
            if schema is None:
                raw = tool.model_dump(by_alias=True)
                schema = raw.get("input_schema", raw.get("inputSchema"))
            self.assertIsInstance(schema, dict)
            self.assertIn("image_context", schema["properties"])
            self.assertNotIn("image_context", schema.get("required", []))
            image_context = schema["properties"]["image_context"]
            for removed in ('"description":', '"minLength":', '"uniqueItems":'):
                self.assertNotIn(removed, json.dumps(image_context))
            self.assertEqual(image_context["type"], "object")
            self.assertEqual(set(image_context["required"]), {"summaries", "reuse_image_ids"})
            self.assertIs(image_context["additionalProperties"], False)
            self.assertEqual(set(image_context["properties"]), {"summaries", "reuse_image_ids"})
            summaries = image_context["properties"]["summaries"]
            self.assertEqual(summaries["type"], "array")
            item = summaries["items"]
            self.assertEqual(item["type"], "object")
            self.assertEqual(set(item["required"]), {"image_id", "label", "summary"})
            self.assertIs(item["additionalProperties"], False)
            self.assertEqual(set(item["properties"]), {"image_id", "label", "summary"})
            for field in ("image_id", "label", "summary"):
                self.assertEqual(item["properties"][field]["type"], "string")
            reuse = image_context["properties"]["reuse_image_ids"]
            self.assertEqual(reuse["type"], "array")
            self.assertEqual(reuse["items"]["type"], "string")

    async def test_three_visible_images_are_summarized_with_the_terminal_call_without_an_extra_request(self):
        self.server.responses["observe_phone_image"] = support.native_result({"ok": True}, image=self.a)
        self.server.responses["observe_phone_image_hd"] = support.CallToolResult(content=[
            support.TextContent(type="text", text=json.dumps({"ok": True, "image_stream_order": ["low", "hd"]})),
            support.ImageContent(type="image", data=base64.b64encode(self.b).decode(), mimeType="image/jpeg"),
            support.ImageContent(type="image", data=base64.b64encode(self.c).decode(), mimeType="image/jpeg"),
        ])

        def script(number, request):
            if number == 1:
                self.assertNotIn("本次共", request["system_prompt"])
                return [support.function_call("observe_phone_image", {}, "phone_first"),
                        support.function_call("observe_phone_image_hd", {"pan_deg": 30, "tilt_deg": 0,
                                                                   "resolution": "both"}, "pocket_first")]
            self.assertEqual(number, 2, "Image summaries must not add a model round")
            self.assertCountEqual(image_bytes(request["input"]), [self.a, self.b, self.c])
            self.assertIn("本次共3张实际可见图片", request["system_prompt"])
            self.assertIn(IMAGE_CONTEXT_INSTRUCTIONS, request["system_prompt"])
            self.assertIn("随本次调用填写，不另开总结轮次", request["system_prompt"])
            ids = self.state.image_visible_ids
            self.assertEqual(len(ids), 3)
            metadata = annotation([summarized(image_id, "图" + str(index), "任务相关可见特征" + str(index))
                                   for index, image_id in enumerate(ids)])
            return [support.function_call("step", {**support.STEP_ARGS, "image_context": metadata}, "go")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 2)
        self.assertEqual(self.state.batches_used, 1)
        self.assertEqual(self.state.terminal_result["kind"], "step")
        ids = self.ids("observe_phone_image") + self.ids("observe_phone_image_hd")
        self.assertEqual(len(ids), 3)
        self.assertTrue(all(self.store.latest_image_annotation(image_id) is not None for image_id in ids))
        self.assertEqual([name for name, _ in self.server.backend_calls],
                         ["observe_phone_image", "observe_phone_image_hd", "step"])
        self.assertTrue(all("image_context" not in arguments for _, arguments in self.server.backend_calls))

    async def test_explicit_reuse_merges_new_images_and_default_keeps_latest_round_summaries_only(self):
        self.server.responses["observe_phone_image"] = support.native_result({"ok": True}, image=self.a)
        self.server.responses["observe_phone_image_hd"] = support.CallToolResult(content=[
            support.TextContent(type="text", text=json.dumps({"ok": True, "image_stream_order": ["low", "hd"]})),
            support.ImageContent(type="image", data=base64.b64encode(self.b).decode(), mimeType="image/jpeg"),
            support.ImageContent(type="image", data=base64.b64encode(self.c).decode(), mimeType="image/jpeg"),
        ])

        def script(number, request):
            if number == 1:
                self.assertFalse(image_bytes(request["input"]))
                return [support.function_call("observe_phone_image", {"view": "first"}, "phone_a")]
            aid = self.ids("observe_phone_image")[0]
            self.assertIn(aid, str(request["input"]))
            if number == 2:
                self.assertEqual(image_bytes(request["input"]), [self.a])
                return [support.function_call("observe_phone_image_hd", {"pan_deg": 30, "tilt_deg": 0, "resolution": "both",
                    "image_context": annotation([summarized(aid, "LABEL_A_V1", "A_PUBLIC_SUMMARY_V1")], [aid])}, "pocket_bc")]
            bid, cid = self.ids("observe_phone_image_hd")
            if number == 3:
                self.assertCountEqual(image_bytes(request["input"]), [self.a, self.b, self.c])
                self.assertIn("A_PUBLIC_SUMMARY_V1", request_text(request))
                return [support.function_call("memory_overview", {"image_context": annotation([
                    summarized(aid, "LABEL_A_V2", "A_PUBLIC_SUMMARY_V2"),
                    summarized(bid, "LABEL_B", "B_PUBLIC_SUMMARY"),
                    summarized(cid, "LABEL_C", "C_PUBLIC_SUMMARY")])}, "text_only")]
            self.assertEqual(number, 4, "An accepted step must not trigger another model request")
            self.assertFalse(image_bytes(request["input"]))
            text = request_text(request)
            for summary in ("A_PUBLIC_SUMMARY_V2", "B_PUBLIC_SUMMARY", "C_PUBLIC_SUMMARY"):
                self.assertIn(summary, text)
            self.assertNotIn("A_PUBLIC_SUMMARY_V1", text)
            self.assertNotIn("LABEL_A_V1", text)
            return [support.function_call("step", support.STEP_ARGS, "finish_step")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 4)
        for request in model.requests:
            for item in request["input"]:
                if isinstance(item, dict) and item.get("type") == "function_call":
                    self.assertNotIn("image_context", json.loads(item["arguments"]))
        pocket_calls = [item for item in model.requests[2]["input"]
                        if isinstance(item, dict) and item.get("type") == "function_call"
                        and item.get("name") == "observe_phone_image_hd"]
        self.assertEqual(json.loads(pocket_calls[0]["arguments"]),
                         {"pan_deg": 30, "tilt_deg": 0, "resolution": "both"})
        self.assertEqual(self.state.batches_used, 3)
        self.assertEqual(self.state.terminal_result["kind"], "step")
        for _, arguments in self.server.backend_calls:
            self.assertNotIn("image_context", arguments)
        raw = self.all_raw_text()
        self.assertIn("A_PUBLIC_SUMMARY_V1", raw)
        self.assertIn("A_PUBLIC_SUMMARY_V2", raw)
        aid = self.ids("observe_phone_image")[0]
        self.assertEqual(self.store.get_image(aid)[1], self.a)
        latest = self.store.latest_image_annotation(aid)
        self.assertEqual(latest["label"], "LABEL_A_V2")
        self.assertEqual(latest["summary"], "A_PUBLIC_SUMMARY_V2")
        self.assertEqual(latest["version"], 2)
        notes = self.store.list_records(kind="image_annotation", limit=100)["records"]
        original_notes = [self.store.get_record(item["record_id"])["content"] for item in notes]
        self.assertTrue(any("A_PUBLIC_SUMMARY_V1" in json.dumps(note) for note in original_notes))

    async def test_blank_labels_and_summaries_and_invalid_ids_remain_missing_without_blocking_valid_tools(self):
        self.server.responses["observe_phone_image"] = support.native_result({"ok": True}, image=self.a)
        unseen_record = self.store.add_record("tool_result", {"type": "image", "mimeType": "image/jpeg",
            "data": base64.b64encode(self.b).decode()}, source="offline_unseen_picture")
        unseen = self.store.get_record(unseen_record)["image_ids"][0]
        unknown = "img_" + "f" * 32

        def script(number, request):
            if number == 1:
                return [support.function_call("observe_phone_image", {}, "seen_a")]
            if number == 2:
                aid = self.ids("observe_phone_image")[0]
                self.assertEqual(image_bytes(request["input"]), [self.a])
                return [support.function_call("memory_overview", {"image_context": annotation([
                    summarized(aid, " \t\n", "BLANK_LABEL_MUST_NOT_APPEAR"),
                    summarized(aid, "EMPTY_SUMMARY_LABEL", ""),
                    summarized(aid, "BLANK_SUMMARY_LABEL", " \t\n"),
                    summarized(unseen, "UNSEEN_MUST_NOT_APPEAR", "UNSEEN_MUST_NOT_APPEAR"),
                    summarized(unknown, "UNKNOWN_MUST_NOT_APPEAR", "UNKNOWN_MUST_NOT_APPEAR")],
                    [unseen, unknown])}, "bad_annotation")]
            self.assertEqual(number, 3)
            self.assertFalse(image_bytes(request["input"]))
            self.assertNotIn("UNSEEN_MUST_NOT_APPEAR", request_text(request))
            self.assertNotIn("UNKNOWN_MUST_NOT_APPEAR", request_text(request))
            self.assertNotIn("BLANK_LABEL_MUST_NOT_APPEAR", request_text(request))
            return [support.function_call("step", support.STEP_ARGS, "valid_step")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 3)
        self.assertEqual(self.state.batches_used, 2)
        self.assertEqual([name for name, _ in self.server.backend_calls], ["observe_phone_image", "memory_overview", "step"])
        self.assertTrue(self.state.terminal_result["receipt"]["accepted"])
        self.assertIsNone(self.store.latest_image_annotation(unseen))
        aid = self.ids("observe_phone_image")[0]
        self.assertIsNone(self.store.latest_image_annotation(aid))
        request = self.state.image_requests[1]
        self.assertEqual(request["images"][0]["annotation_status"], "missing")
        self.assertIn(aid, self.state.image_missing_ids)
        self.assertEqual(request["annotation_record_ids"], [])
        self.assertEqual(request["reuse_image_ids"], [])
        self.assertEqual(sum("图片标签或总结缺失" in issue for issue in request["issues"]), 3)
        self.assertEqual(self.store.get_record(request["decision_record_id"])["content"]["missing_image_ids"], [aid])

    async def test_duplicate_reuse_ids_are_deduplicated_locally_in_first_selected_order(self):
        self.server.responses["observe_phone_image_hd"] = support.CallToolResult(content=[
            support.ImageContent(type="image", data=base64.b64encode(data).decode(), mimeType="image/jpeg")
            for data in (self.a, self.b)])

        def script(number, request):
            if number == 1:
                return [support.function_call("observe_phone_image_hd", {"pan_deg": 0, "tilt_deg": 0,
                                                                    "resolution": "both"}, "capture_reuse")]
            aid, bid = self.ids("observe_phone_image_hd")
            if number == 2:
                self.assertEqual(image_bytes(request["input"]), [self.a, self.b])
                summaries = [summarized(image_id, "图" + str(index), "公开观察" + str(index))
                             for index, image_id in enumerate((aid, bid))]
                return [support.function_call("memory_overview", {"image_context": annotation(
                    summaries, [bid, aid, bid, aid])}, "duplicate_reuse")]
            self.assertEqual(number, 3)
            self.assertEqual(self.state.image_requests[1]["reuse_image_ids"], [bid, aid])
            self.assertEqual(self.state.image_visible_ids, [bid, aid])
            self.assertEqual(image_bytes(request["input"]), [self.b, self.a])
            return [support.function_call("answer_user", support.ANSWER_ARGS, "reuse_answer")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 3)
        self.assertEqual(self.state.terminal_result["kind"], "answer")

    async def test_annotation_omission_is_recorded_without_extra_model_requests_or_motion_refusal(self):
        self.server.responses["observe_phone_image"] = support.native_result({"ok": True}, image=self.a)

        def script(number, request):
            if number == 1:
                return [support.function_call("observe_phone_image", {}, "no_note_picture")]
            self.assertEqual(number, 2)
            self.assertEqual(image_bytes(request["input"]), [self.a])
            return [support.function_call("step", support.STEP_ARGS, "step_without_note")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 2)
        self.assertEqual(self.state.terminal_result["kind"], "step")
        self.assertEqual(self.state.batches_used, 1)
        aid = self.ids("observe_phone_image")[0]
        self.assertIsNone(self.store.latest_image_annotation(aid))
        self.assertTrue(self.state.image_requests[-1]["issues"])

    async def test_only_the_first_tool_annotation_takes_effect_while_both_tools_still_execute(self):
        self.server.responses["observe_phone_image"] = support.native_result({"ok": True}, image=self.a)

        def script(number, request):
            if number == 1:
                return [support.function_call("observe_phone_image", {}, "first_picture")]
            if number == 2:
                aid = self.ids("observe_phone_image")[0]
                return [support.function_call("memory_overview", {"image_context": annotation([
                    summarized(aid, "FIRST_ANNOTATION_LABEL", "FIRST_ANNOTATION_SUMMARY")])}, "first_annotation"),
                    support.function_call("observe_realsense_color", {"image_context": annotation([
                        summarized(aid, "SECOND_IGNORED_LABEL", "SECOND_IGNORED_SUMMARY")])}, "ignored_annotation")]
            self.assertEqual(number, 3)
            self.assertIn("FIRST_ANNOTATION_SUMMARY", request_text(request))
            self.assertNotIn("SECOND_IGNORED_SUMMARY", request_text(request))
            self.assertFalse(image_bytes(request["input"]))
            return [support.function_call("answer_user", support.ANSWER_ARGS, "answer")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 3)
        self.assertEqual(self.state.batches_used, 2)
        self.assertCountEqual([name for name, _ in self.server.backend_calls],
                              ["observe_phone_image", "memory_overview", "observe_realsense_color", "answer_user"])
        self.assertTrue(all("image_context" not in arguments for _, arguments in self.server.backend_calls))
        self.assertIn("SECOND_IGNORED_SUMMARY", self.all_raw_text(), "Ignoring an annotation must not erase its original public output")
        self.assertEqual(self.store.latest_image_annotation(self.ids("observe_phone_image")[0])["label"], "FIRST_ANNOTATION_LABEL")

    async def test_identical_new_samples_keep_distinct_image_ids_and_only_latest_sample_is_sent(self):
        self.server.responses["observe_phone_image"] = [support.native_result({"ok": True}, image=self.a),
                                                        support.native_result({"ok": True}, image=self.a)]

        def script(number, request):
            if number == 1:
                return [support.function_call("observe_phone_image", {}, "same_bytes_first")]
            if number == 2:
                aid = self.ids("observe_phone_image")[0]
                return [support.function_call("observe_phone_image", {"image_context": annotation([
                    summarized(aid, "EARLIER_SAMPLE", "Earlier sample public summary")])}, "same_bytes_second")]
            self.assertEqual(number, 3)
            ids = self.ids("observe_phone_image")
            self.assertEqual(len(ids), 2)
            self.assertNotEqual(ids[0], ids[1])
            self.assertIn(ids[1], str(request["input"]))
            self.assertEqual(image_bytes(request["input"]), [self.a])
            return [support.function_call("answer_user", support.ANSWER_ARGS, "same_bytes_answer")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 3)
        self.assertEqual(self.state.batches_used, 2)
        self.assertEqual(self.store.overview()["counts"]["images"], 2)
        self.assertEqual(len(list(self.store.assets.iterdir())), 1)

    async def test_memory_image_retrieval_keeps_its_original_image_id_and_historical_metadata(self):
        original_record = self.store.add_record("tool_result", {"type": "image", "mimeType": "image/jpeg",
            "data": base64.b64encode(self.a).decode()}, cycle=0, source="observe_phone_image")
        aid = self.store.get_record(original_record)["image_ids"][0]

        def script(number, request):
            if number == 1:
                self.assertFalse(image_bytes(request["input"]))
                return [support.function_call("memory_read_image", {"image_id": aid}, "original_id_retrieval")]
            self.assertEqual(number, 2)
            self.assertEqual(image_bytes(request["input"]), [self.a])
            self.assertIn(aid, str(request["input"]))
            visible = self.state.image_requests[-1]["images"]
            self.assertEqual([item["image_id"] for item in visible], [aid])
            self.assertFalse(visible[0]["metadata"]["fresh"])
            self.assertTrue(visible[0]["metadata"]["historical"])
            return [support.function_call("step", {**support.STEP_ARGS, "image_context": annotation([
                summarized(aid, "HISTORICAL_REFERENCE", "这是明确读取的历史画面，不能当成实时观察。")])}, "history_decision")]

        model, _ = await self.run_sdk(script)
        self.assertEqual(len(model.requests), 2)
        self.assertEqual(self.state.batches_used, 1)
        self.assertEqual(self.store.overview()["counts"]["images"], 1)
        self.assertFalse(self.store.get_image(aid)[0]["fresh"])
        self.assertEqual(self.store.get_image(aid)[1], self.a)


if __name__ == "__main__":
    unittest.main()
