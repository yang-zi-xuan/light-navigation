"""Task reference assets and model descriptions remain separate raw records."""
import base64
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from agent_harness.memory_store import MemoryStore
from agent_harness.legacy_api_contract import REFERENCE_INSTRUCTIONS as LEGACY_REFERENCE_INSTRUCTIONS
from agent_harness.task_references import REFERENCE_INSTRUCTIONS

try:
    from agent_harness import memory_mcp
except ModuleNotFoundError as exc:
    if exc.name != "mcp":
        raise
    memory_mcp = None


def reference(store, reference_id="reference_1", request="request_1", payload=b"user original image\x00\xff"):
    content = {"role": "task_reference", "reference_id": reference_id, "source_request_id": request,
               "name": "door.png", "source_path": "/task/images/door.png", "width": 1280, "height": 720,
               "imported_at_unix_ns": 1793520000000000000,
               "image": {"type": "image", "data": base64.b64encode(payload).decode(), "mimeType": "image/png"}}
    record_id = store.add_record("task_reference", content, cycle=0, source="user_reference")
    return record_id, store.get_record(record_id)["image_ids"][0], content


class ReferenceMemoryTests(unittest.TestCase):
    def test_reference_understanding_contract_is_kept_in_legacy_api_only(self):
        self.assertEqual(REFERENCE_INSTRUCTIONS, LEGACY_REFERENCE_INSTRUCTIONS)
        for field in ("reference_id", "name", "label", "summary", "description"):
            self.assertIn(field, REFERENCE_INSTRUCTIONS)

    def test_reference_image_keeps_exact_bytes_and_import_provenance_without_capture_time(self):
        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory), "task_reference_test")
            try:
                record_id, image_id, original = reference(store)
                metadata, payload = store.get_image(image_id)
                self.assertEqual(payload, b"user original image\x00\xff")
                self.assertEqual(metadata["role"], "task_reference")
                for key in ("reference_id", "source_request_id", "name", "source_path", "width", "height", "imported_at_unix_ns"):
                    self.assertEqual(metadata[key], original[key])
                self.assertFalse(metadata["fresh"])
                self.assertFalse(metadata["historical"])
                self.assertNotIn("stamp_ns", metadata)
                self.assertNotIn("receive_time_ns", metadata)
                self.assertEqual(store.get_record(record_id, hydrate_images=True)["content"], original)
            finally:
                store.close()

    def test_duplicate_image_bytes_keep_independent_reference_and_request_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory), "task_reference_test")
            try:
                _, first, _ = reference(store, "reference_1", "request_1")
                _, second, _ = reference(store, "reference_2", "request_2")
                self.assertNotEqual(first, second)
                self.assertEqual(store.get_image(first)[0]["source_request_id"], "request_1")
                self.assertEqual(store.get_image(second)[0]["reference_id"], "reference_2")
                self.assertEqual(len(list(store.assets.iterdir())), 1)
            finally:
                store.close()

    def test_description_is_independently_paginated_without_rewriting_original_image(self):
        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory), "task_reference_test")
            try:
                image_record, image_id, _ = reference(store)
                before = store.get_record(image_record)
                description = {"role": "reference_description", "model_generated": True,
                               "reference_id": "reference_1", "source_request_id": "request_1",
                               "image_id": image_id, "description": "原始模型说明\n" * 10000}
                record_id = store.add_record("reference_description", description, cycle=0,
                                             source="astra", refs=[image_record, image_id])
                output, offset = [], 0
                while True:
                    page = store.read_text(record_id, offset=offset, limit=997)
                    self.assertEqual(page["kind"], "reference_description")
                    self.assertEqual(page["role"], "reference_description")
                    self.assertEqual(page["reference_id"], "reference_1")
                    output.append(page["text"])
                    if page["next_offset"] is None:
                        break
                    offset = page["next_offset"]
                self.assertEqual("".join(output), json.dumps(description, ensure_ascii=False, indent=2))
                self.assertEqual(page["image_ids"], [])
                self.assertEqual(store.get_record(image_record), before)
            finally:
                store.close()

    def test_reference_ids_cannot_cross_task_boundaries(self):
        with tempfile.TemporaryDirectory() as directory:
            first = MemoryStore(Path(directory) / "one", "task_one")
            second = MemoryStore(Path(directory) / "two", "task_two")
            try:
                _, image_id, _ = reference(first)
                with self.assertRaises(KeyError):
                    second.get_image(image_id)
            finally:
                first.close()
                second.close()


@unittest.skipIf(memory_mcp is None, "MCP package is unavailable")
class ReferenceMemoryMcpTests(unittest.IsolatedAsyncioTestCase):
    async def test_reference_image_and_description_tools_have_distinct_roles_and_original_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = MemoryStore(Path(directory), "task_reference_test")
            reader = MemoryStore.open_readonly(directory, "task_reference_test")
            try:
                image_record, image_id, _ = reference(writer)
                description = {"role": "reference_description", "model_generated": True,
                               "reference_id": "reference_1", "description": "门是绿色的，右侧有把手。"}
                desc_id = writer.add_record("reference_description", description, source="astra", refs=[image_record])
                with patch.object(memory_mcp, "_memory", reader), patch.dict(os.environ, {
                        "VLN_MEMORY_DIR": str(Path(directory).resolve()), "VLN_MEMORY_TASK_ID": writer.task_id}):
                    image = await memory_mcp.call_tool(None, SimpleNamespace(name="memory_read_image", arguments={"image_id": image_id}))
                    page = await memory_mcp.call_tool(None, SimpleNamespace(name="memory_read", arguments={"record_id": desc_id}))
                self.assertEqual(json.loads(image.content[0].text)["role"], "task_reference")
                self.assertEqual(base64.b64decode(image.content[1].data), b"user original image\x00\xff")
                self.assertEqual(len(page.content), 1)
                self.assertEqual(json.loads(page.content[0].text)["kind"], "reference_description")
                self.assertTrue(reader.readonly)
            finally:
                reader.close()
                writer.close()


if __name__ == "__main__":
    unittest.main()
