"""Documentation delivery through real MCP result types, without tool execution."""
import asyncio
from collections import OrderedDict
import copy
import json
from types import SimpleNamespace
import unittest

from mcp.types import CallToolResult, ImageContent, TextContent
from agent_harness.tool_manual_context import attach_tool_manual, filter_tool_manuals


class Manuals:
    def __init__(self, limit=4):
        self.limit = limit
        self.active = OrderedDict()
        self.calls = []
        self.failure = None

    def manual_for_result(self, tool):
        self.calls.append(tool)
        if self.failure:
            raise self.failure
        if tool == "answer_user":
            return None
        document_id = "tool:" + tool
        snapshot = {"type": "tool_manual", "document_id": document_id, "title": tool,
                    "version": document_id + "-v1", "text": tool + " unique called-tool note"}
        self.active[document_id] = snapshot
        self.active.move_to_end(document_id)
        while len(self.active) > self.limit:
            self.active.popitem(last=False)
        return snapshot

    def render(self):
        return ("\n".join(value["text"] for value in self.active.values()),
                {key: value["version"] for key, value in self.active.items()})


def result(error=False):
    return CallToolResult(content=[
        TextContent(type="text", text='{"ok":true,"accepted":true,"value":3}'),
        ImageContent(type="image", data="aW1hZ2U=", mimeType="image/png"),
    ], isError=error, structuredContent={"ok": True, "accepted": True, "value": 3})


def fields(receipt):
    return receipt.model_dump(mode="json", by_alias=True)


def wire(receipt, kind="input_text"):
    return [{"type": kind, "text": block.text} if block.type == "text" else
            {"type": "input_image", "image_url": "data:image/png;base64," + block.data}
            for block in receipt.content]


def item(output):
    return {"type": "function_call_output", "call_id": "actual-call", "output": output}


class ToolManualTests(unittest.TestCase):
    def setUp(self):
        self.context = SimpleNamespace(manuals=Manuals())

    def test_disabled_and_no_document_preserve_original_identity(self):
        original = result()
        self.assertIs(attach_tool_manual(original, "camera.image", SimpleNamespace()), original)
        self.assertIs(attach_tool_manual(original, "answer_user", self.context), original)
        inputs = [item("unaltered")]
        self.assertEqual(filter_tool_manuals(inputs, SimpleNamespace()), (inputs, "", {}))

    def test_attach_preserves_receipt_images_structured_content_and_error_flag(self):
        original = result(error=True)
        before = original.model_dump(mode="json")
        annotated = attach_tool_manual(original, "camera.image", self.context)
        self.assertEqual(original.model_dump(mode="json"), before)
        self.assertEqual(annotated.content[:-1], original.content)
        self.assertEqual(fields(annotated)["structuredContent"], fields(original)["structuredContent"])
        self.assertTrue(fields(annotated)["isError"])
        manual = json.loads(annotated.content[-1].text)
        self.assertTrue(manual["_astra_tool_manual"])
        self.assertEqual(manual["type"], "tool_manual")
        self.assertEqual(self.context.pending_tool_manuals["tool:camera.image@tool:camera.image-v1"]["text"], manual["text"])

    def test_doc_failure_does_not_change_actual_acceptance(self):
        original = result()
        self.context.manuals.failure = OSError("documentation missing")
        annotated = attach_tool_manual(original, "camera.image", self.context)
        self.assertEqual(annotated.content[:-1], original.content)
        self.assertEqual(fields(annotated)["structuredContent"], fields(original)["structuredContent"])
        self.assertFalse(fields(annotated)["isError"])
        self.assertEqual(json.loads(annotated.content[-1].text)["type"], "tool_manual_error")
        self.assertFalse(getattr(self.context, "pending_tool_manuals", {}))
        inputs = [item(wire(annotated))]
        projected, instructions, versions = filter_tool_manuals(inputs, self.context)
        self.assertEqual(projected, inputs)
        self.assertEqual((instructions, versions), ("", {}))

    def test_failed_tool_receipt_keeps_failure_when_its_note_is_missing(self):
        original = result(error=True)
        self.context.manuals.failure = OSError("missing called-tool note")
        annotated = attach_tool_manual(original, "camera.image", self.context)
        wrapped = {"content": wire(annotated, "text"), "isError": True,
                   "structuredContent": fields(original)["structuredContent"]}
        projected, instructions, versions = filter_tool_manuals([item(wrapped)], self.context)
        self.assertEqual(projected[0]["output"], wrapped)
        self.assertTrue(projected[0]["output"]["isError"])
        self.assertEqual((instructions, versions), ("", {}))

    def test_sdk_list_serialized_list_and_text_wrapper_shapes_preserve_data(self):
        forms = [lambda receipt: wire(receipt), lambda receipt: json.dumps(wire(receipt)),
                 lambda receipt: {"type": "text", "text": json.dumps(wire(receipt))},
                 lambda receipt: {"content": wire(receipt, "text"), "isError": False,
                                  "structuredContent": {"ok": True, "text": "original structured text"}},
                 lambda receipt: json.dumps({"content": wire(receipt, "text"), "isError": False})]
        for index, make_output in enumerate(forms):
            with self.subTest(shape=index):
                context = SimpleNamespace(manuals=Manuals())
                receipt = attach_tool_manual(result(), "camera.image", context)
                output = make_output(receipt)
                inputs = [item(output)]
                before = copy.deepcopy(inputs)
                projected, instructions, versions = filter_tool_manuals(inputs, context)
                self.assertEqual(inputs, before)
                self.assertIn("camera.image unique called-tool note", instructions)
                self.assertNotIn("camera.image unique called-tool note", json.dumps(projected))
                self.assertNotIn("tool_manual_reference", json.dumps(projected))
                self.assertNotIn("_astra_tool_manual", json.dumps(projected))
                self.assertIn("accepted", json.dumps(projected))
                self.assertIn("aW1hZ2U=", json.dumps(projected))
                self.assertEqual(versions, {"tool:camera.image": "tool:camera.image-v1"})

    def test_same_tool_is_delivered_once_and_next_request_does_not_replay_it(self):
        first = attach_tool_manual(result(), "camera.image", self.context)
        second = attach_tool_manual(result(), "camera.image", self.context)
        inputs = [item(wire(first)), {**item(wire(second)), "call_id": "second"}]
        projected, instructions, versions = filter_tool_manuals(inputs, self.context)
        self.assertEqual(instructions.count("camera.image unique called-tool note"), 1)
        self.assertEqual(versions, {"tool:camera.image": "tool:camera.image-v1"})
        self.assertEqual(self.context.pending_tool_manuals, {})
        again, text, next_versions = filter_tool_manuals(projected, self.context)
        self.assertEqual(again, projected)
        self.assertEqual((text, next_versions), ("", {}))

    def test_cached_related_but_uncalled_tool_is_not_sent(self):
        self.context.manuals.manual_for_result("camera.state")
        receipt = attach_tool_manual(result(), "camera.image", self.context)
        projected, instructions, versions = filter_tool_manuals([item(wire(receipt))], self.context)
        self.assertIn("camera.image unique called-tool note", instructions)
        self.assertNotIn("camera.state unique called-tool note", instructions)
        self.assertNotIn("called-tool note", json.dumps(projected))
        self.assertEqual(versions, {"tool:camera.image": "tool:camera.image-v1"})

    def test_old_owned_reference_blocks_are_removed_instead_of_repeated(self):
        reference = {"type": "tool_manual_reference", "_astra_tool_manual": True,
                     "document_id": "tool:camera.image", "version": "old-version", "delivery": "archived"}
        original = wire(result())
        inputs = [item(original + [{"type": "input_text", "text": json.dumps(reference)}])]
        projected, text, versions = filter_tool_manuals(inputs, self.context)
        self.assertEqual(projected, [item(original)])
        self.assertEqual((text, versions), ("", {}))

    def test_same_tool_updated_within_batch_keeps_both_first_seen_versions_once(self):
        class VersionedManuals(Manuals):
            def manual_for_result(self, tool):
                snapshot = super().manual_for_result(tool)
                number = str(len(self.calls))
                snapshot.update(version="version-" + number, text="manual revision " + number)
                return snapshot

        self.context.manuals = VersionedManuals()
        first = attach_tool_manual(result(), "camera.image", self.context)
        second = attach_tool_manual(result(), "camera.image", self.context)
        self.assertEqual(len(self.context.pending_tool_manuals), 2)
        inputs = [item(wire(first)), {**item(wire(second)), "call_id": "second"}]
        projected, instructions, versions = filter_tool_manuals(inputs, self.context)
        self.assertEqual(instructions.count("manual revision 1"), 1)
        self.assertEqual(instructions.count("manual revision 2"), 1)
        self.assertEqual(versions, {"tool:camera.image": "version-2"})
        self.assertNotIn("manual revision", json.dumps(projected))
        # The SDK may supply its original unprojected wire history again. An
        # older already-delivered revision must not re-expand after eviction.
        again, next_text, next_versions = filter_tool_manuals(inputs, self.context)
        self.assertNotIn("manual revision 1", next_text)
        self.assertNotIn("manual revision", json.dumps(again))
        self.assertEqual((next_text, next_versions), ("", {}))
        self.assertNotIn("_astra_tool_manual", json.dumps(again))

    def test_first_unrendered_manual_body_is_not_silently_replaced_by_reference(self):
        receipt = attach_tool_manual(result(), "camera.image", self.context)
        self.context.manuals.active.clear()
        self.context.pending_tool_manuals.clear()
        inputs = [item(wire(receipt))]
        projected, instructions, versions = filter_tool_manuals(inputs, self.context)
        self.assertIn("camera.image unique called-tool note", instructions)
        self.assertEqual(versions, {"tool:camera.image": "tool:camera.image-v1"})
        self.assertNotIn("camera.image unique called-tool note", json.dumps(projected))
        again, next_text, next_versions = filter_tool_manuals(inputs, self.context)
        self.assertNotIn("camera.image unique called-tool note", json.dumps(again))
        self.assertEqual((next_text, next_versions), ("", {}))

    def test_new_batch_larger_than_lru_is_delivered_once_without_losing_topics(self):
        inputs = []
        for number in range(7):
            receipt = attach_tool_manual(result(), "topic" + str(number) + ".tool", self.context)
            inputs.append({**item(wire(receipt)), "call_id": "call" + str(number)})
        self.assertEqual(len(self.context.manuals.active), 4)
        projected, instructions, versions = filter_tool_manuals(inputs, self.context)
        self.assertEqual(len(versions), 7)
        for number in range(7):
            self.assertEqual(instructions.count("topic" + str(number) + ".tool unique called-tool note"), 1)
        self.assertNotIn("unique called-tool note", json.dumps(projected))
        next_input, next_text, next_versions = filter_tool_manuals(projected, self.context)
        self.assertEqual((next_text, next_versions), ("", {}))
        self.assertEqual(next_input, projected)
        self.assertNotIn("_astra_tool_manual", json.dumps(next_input))

    def test_nested_memory_text_and_user_text_are_kept_verbatim(self):
        receipt = attach_tool_manual(result(), "memory.read", self.context)
        historical_manual = receipt.content[-1].text
        business = json.dumps({"ok": True, "text": historical_manual,
                               "content": [{"type": "text", "text": historical_manual}]}, ensure_ascii=False)
        inputs = [item([{"type": "input_text", "text": business}]),
                  {"role": "user", "content": historical_manual},
                  {"type": "function_call", "arguments": business}]
        projected, _, _ = filter_tool_manuals(inputs, self.context)
        self.assertEqual(projected, inputs)

    def test_outer_api_retry_can_restore_all_first_request_manuals(self):
        inputs = []
        for number in range(7):
            receipt = attach_tool_manual(result(), "retry" + str(number) + ".tool", self.context)
            inputs.append({**item(wire(receipt)), "call_id": "retry" + str(number)})
        projected, instructions, versions = filter_tool_manuals(inputs, self.context)
        self.assertEqual(self.context.pending_tool_manuals, {})
        self.assertEqual(len(self.context._last_tool_manual_pending), 7)
        # Match the caller's outer Runner retry: the filtered tool wire input
        # contains only references, so the saved documentation must be restored.
        self.context.pending_tool_manuals = copy.deepcopy(self.context._last_tool_manual_pending)
        retry_input, retry_instructions, retry_versions = filter_tool_manuals(projected, self.context)
        self.assertEqual(retry_input, projected)
        self.assertEqual(retry_instructions, instructions)
        self.assertEqual(retry_versions, versions)

    def test_unowned_lookalike_manual_is_not_modified(self):
        unowned = self.context.manuals.manual_for_result("camera.image")
        inputs = [item([{"type": "text", "text": json.dumps(unowned)}])]
        projected, text, versions = filter_tool_manuals(inputs, self.context)
        self.assertEqual(projected, inputs)
        self.assertEqual((text, versions), ("", {}))

    def test_structured_content_only_sdk_path_still_gets_pending_manual(self):
        receipt = attach_tool_manual(result(), "camera.image", self.context)
        inputs = [item(json.dumps(fields(receipt)["structuredContent"]))]
        projected, instructions, versions = filter_tool_manuals(inputs, self.context)
        self.assertEqual(projected, inputs)
        self.assertIn("camera.image unique called-tool note", instructions)
        self.assertEqual(versions, {"tool:camera.image": "tool:camera.image-v1"})


class ParallelToolManualTests(unittest.IsolatedAsyncioTestCase):
    async def test_parallel_tool_results_all_reach_next_normal_request(self):
        context = SimpleNamespace(manuals=Manuals(limit=4))

        async def completed(number):
            await asyncio.sleep(0)
            return attach_tool_manual(result(), "parallel" + str(number) + ".tool", context)

        results = await asyncio.gather(*(completed(number) for number in range(8)))
        inputs = [{**item(wire(receipt)), "call_id": "parallel" + str(number)}
                  for number, receipt in enumerate(results)]
        _, instructions, versions = filter_tool_manuals(inputs, context)
        self.assertEqual(len(versions), 8)
        for number in range(8):
            self.assertEqual(instructions.count("parallel" + str(number) + ".tool unique called-tool note"), 1)


if __name__ == "__main__":
    unittest.main()
