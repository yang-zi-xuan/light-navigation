"""Append-only public image interpretations and identity-safe request archives."""
import base64
import copy
from contextlib import closing
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sqlite3
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from agent_harness.memory_store import MemoryStore


def image(payload=b"original picture bytes", mime="image/jpeg"):
    return {"type": "image", "mimeType": mime, "data": base64.b64encode(payload).decode("ascii")}


class ImageAnnotationTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.store = MemoryStore(self.root / "task", "annotations_task")
        self.addCleanup(self.store.close)
        self.source_record = self.store.add_record("tool_result", image(), cycle=1, source="observe_phone_image")
        self.image_id = self.store.get_record(self.source_record)["image_ids"][0]

    def test_append_versions_keep_original_text_bytes_and_previous_records(self):
        original = self.store.get_image(self.image_id)[1]
        summary = "原文和空白  \n" + "细节\n" * 10000
        first = self.store.add_image_annotation(self.image_id, "第一标签  ", summary, cycle=1,
            model_request=2, model_record_id="public_model_record", source_request_id="user_input")
        before = copy.deepcopy(self.store.get_record(first["record_id"]))
        second = self.store.add_image_annotation(self.image_id, "新阶段标签", "新阶段公开总结", cycle=2, model_request=1)
        self.assertEqual((first["version"], second["version"]), (1, 2))
        self.assertEqual(self.store.get_record(first["record_id"]), before)
        self.assertEqual(self.store.get_record(first["record_id"])["content"]["summary"], summary)
        self.assertEqual(self.store.latest_image_annotation(self.image_id)["record_id"], second["record_id"])
        self.assertEqual(self.store.get_image(self.image_id)[1], original)
        metadata = self.store.get_image(self.image_id)[0]
        self.assertEqual(metadata["latest_annotation"], {"label": "新阶段标签", "record_id": second["record_id"], "version": 2})
        self.assertNotIn("summary", metadata["latest_annotation"])
        self.assertTrue(metadata["historical"])
        self.assertFalse(metadata["fresh"])
        text = self.store.read_text(first["record_id"], limit=200)
        self.assertEqual(text["role"], "image_annotation")
        self.assertEqual(text["image_id"], self.image_id)
        self.assertIsNotNone(text["next_offset"])

    def test_same_bytes_different_image_ids_have_independent_effective_annotations(self):
        other_record = self.store.add_record("tool_result", image(), cycle=2, source="observe_phone_image")
        other_id = self.store.get_record(other_record)["image_ids"][0]
        self.assertNotEqual(self.image_id, other_id)
        first = self.store.add_image_annotation(self.image_id, "第一帧", "前一时刻")
        second = self.store.add_image_annotation(other_id, "第二帧", "后一时刻")
        self.assertEqual((first["version"], second["version"]), (1, 1))
        self.assertEqual(self.store.latest_image_annotation(self.image_id)["label"], "第一帧")
        self.assertEqual(self.store.latest_image_annotation(other_id)["label"], "第二帧")
        self.assertEqual(len(list(self.store.assets.iterdir())), 1)

    def test_image_filter_links_original_requests_and_all_annotation_versions(self):
        first = self.store.add_image_annotation(self.image_id, "v1", "正文1")
        second = self.store.add_image_annotation(self.image_id, "v2", "正文2", cycle=2)
        request = self.store.add_record("model_request", {"input": [image()]}, image_bindings=[self.image_id])
        ids = {item["record_id"] for item in self.store.list_records(image_id=self.image_id)["records"]}
        self.assertEqual(ids, {self.source_record, first["record_id"], second["record_id"], request})
        history = self.store.list_records(kind="image_annotation", image_id=self.image_id)["records"]
        self.assertEqual([item["record_id"] for item in history], [first["record_id"], second["record_id"]])
        latest = self.store.list_records(image_id=self.image_id, latest_only=True)["records"]
        self.assertEqual([item["record_id"] for item in latest], [second["record_id"]])
        self.assertEqual(self.store.list_records(kind="tool_result", latest_only=True)["records"], [])
        self.assertEqual(self.store.list_records(cycle=1, latest_only=True)["records"], [])

    def test_latest_all_task_query_and_pagination_keep_each_images_current_version(self):
        other = self.store.add_record("tool_result", image(b"different image"), source="camera_two")
        other_id = self.store.get_record(other)["image_ids"][0]
        self.store.add_image_annotation(self.image_id, "old", "old")
        current = self.store.add_image_annotation(self.image_id, "current", "current")
        other_annotation = self.store.add_image_annotation(other_id, "other", "other")
        page = self.store.list_records(latest_only=True, limit=1)
        following = self.store.list_records(latest_only=True, offset=page["next_offset"], limit=1)
        self.assertEqual([page["records"][0]["record_id"], following["records"][0]["record_id"]],
                         [current["record_id"], other_annotation["record_id"]])
        self.assertIsNone(following["next_offset"])

    def test_invalid_annotation_does_not_replace_latest_and_foreign_image_is_rejected(self):
        first = self.store.add_image_annotation(self.image_id, "有效", "有效说明")
        for label, summary in [("", "text"), (" ", "text"), ("label", "\n"), (None, "text"), ("label", 5)]:
            with self.subTest(label=label), self.assertRaises(ValueError):
                self.store.add_image_annotation(self.image_id, label, summary)
        for value in ["true", 1, None]:
            with self.subTest(latest_only=value), self.assertRaises(ValueError):
                self.store.list_records(latest_only=value)
        other = MemoryStore(self.root / "other", "other_task")
        try:
            with self.assertRaises(KeyError):
                other.add_image_annotation(self.image_id, "foreign", "foreign")
            with self.assertRaises(KeyError):
                other.list_records(image_id=self.image_id)
        finally:
            other.close()
        self.assertEqual(self.store.latest_image_annotation(self.image_id)["record_id"], first["record_id"])

    def test_annotation_data_url_looking_text_remains_text_and_adds_no_image(self):
        literal = "data:image/png;base64,bm90IGEgcGljdHVyZQ=="
        result = self.store.add_image_annotation(self.image_id, literal, literal)
        self.assertEqual(self.store.get_record(result["record_id"])["content"]["summary"], literal)
        self.assertEqual(self.store.overview()["counts"]["images"], 1)

    def test_old_readonly_database_without_new_table_is_not_migrated_or_broken(self):
        self.store.close()
        database = self.root / "task" / "memory.sqlite3"
        with closing(sqlite3.connect(database)) as writer, writer:
            writer.execute("DROP TABLE image_annotation_latest")
        before = hashlib.sha256(database.read_bytes()).hexdigest()
        reader = MemoryStore.open_readonly(database.parent, "annotations_task")
        try:
            self.assertIsNone(reader.latest_image_annotation(self.image_id))
            self.assertEqual(reader.list_records(latest_only=True)["records"], [])
            metadata, payload = reader.get_image(self.image_id)
            self.assertIsNone(metadata["latest_annotation"])
            self.assertEqual(payload, b"original picture bytes")
            self.assertTrue(reader.list_records(image_id=self.image_id)["records"])
            with self.assertRaises(PermissionError):
                reader.add_image_annotation(self.image_id, "label", "summary")
        finally:
            reader.close()
        self.assertEqual(hashlib.sha256(database.read_bytes()).hexdigest(), before)

    def test_missing_optional_latest_index_can_recover_annotation_history_readonly(self):
        self.store.add_image_annotation(self.image_id, "old", "old")
        current = self.store.add_image_annotation(self.image_id, "current", "current")
        self.store.close()
        database = self.root / "task" / "memory.sqlite3"
        with closing(sqlite3.connect(database)) as writer, writer:
            writer.execute("DROP TABLE image_annotation_latest")
        reader = MemoryStore.open_readonly(database.parent, "annotations_task")
        try:
            self.assertEqual(reader.latest_image_annotation(self.image_id)["record_id"], current["record_id"])
            self.assertEqual([item["record_id"] for item in reader.list_records(latest_only=True)["records"]], [current["record_id"]])
        finally:
            reader.close()

    def test_explicit_request_binding_preserves_observation_identity_with_identical_bytes(self):
        second = self.store.add_record("tool_result", image(), cycle=2, source="camera")
        second_id = self.store.get_record(second)["image_ids"][0]
        original = {"input": [image(), image()]}
        request = self.store.add_record("model_request", original, image_bindings=[self.image_id, second_id])
        self.assertEqual(self.store.get_record(request)["image_ids"], [self.image_id, second_id])
        self.assertEqual(self.store.get_record(request, hydrate_images=True)["content"], original)
        first_only = self.store.add_record("model_request", {"input": [image()]}, image_bindings=[self.image_id])
        self.assertEqual(self.store.get_record(first_only)["image_ids"], [self.image_id])

    def test_bad_binding_count_hash_mime_and_kind_roll_back_the_request_record(self):
        before = self.store.overview()["counts"]["records"]
        for content, bindings in [({"input": [image()]}, []), ({"input": []}, [self.image_id]),
                                  ({"input": [image(b"wrong bytes")]}, [self.image_id]),
                                  ({"input": [image(mime="image/png")]}, [self.image_id])]:
            with self.subTest(content=content), self.assertRaises(ValueError):
                self.store.add_record("model_request", content, image_bindings=bindings)
            self.assertEqual(self.store.overview()["counts"]["records"], before)
            self.assertEqual(self.store._record_image_bindings, {})
        with self.assertRaises(ValueError):
            self.store.add_record("tool_result", image(), image_bindings=[self.image_id])
        self.assertEqual(self.store.get_record(self.source_record, hydrate_images=True)["content"], image())


@unittest.skipUnless(importlib.util.find_spec("mcp"), "MCP dependency unavailable")
class ImageAnnotationMcpTests(unittest.IsolatedAsyncioTestCase):
    async def test_existing_four_tools_expose_filters_and_only_short_image_metadata(self):
        from agent_harness import memory_mcp
        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory) / "task", "annotation_mcp")
            try:
                source = store.add_record("tool_result", image())
                image_id = store.get_record(source)["image_ids"][0]
                annotation = store.add_image_annotation(image_id, "current label", "PRIVATE_FULL_SUMMARY")
                tools = (await memory_mcp.list_tools(None, None)).tools
                self.assertEqual({tool.name for tool in tools}, {"archive_overview", "archive_list", "archive_read", "archive_read_image"})
                schema = next(tool for tool in tools if tool.name == "archive_list").model_dump(by_alias=True)["inputSchema"]
                self.assertIn("image_id", schema["properties"])
                self.assertIn("latest_only", schema["properties"])
                with (patch.dict(os.environ, {"VLN_MEMORY_TASK_ID": "annotation_mcp"}),
                      patch.object(memory_mcp, "_store", return_value=store)):
                    result = await memory_mcp.call_tool(None, SimpleNamespace(name="archive_list", arguments={"image_id": image_id, "latest_only": True}))
                    picture = await memory_mcp.call_tool(None, SimpleNamespace(name="archive_read_image", arguments={"image_id": image_id}))
                rows = json.loads(result.content[0].text)["records"]
                self.assertEqual([row["record_id"] for row in rows], [annotation["record_id"]])
                meta = json.loads(picture.content[0].text)
                self.assertEqual(meta["latest_annotation"]["record_id"], annotation["record_id"])
                self.assertNotIn("PRIVATE_FULL_SUMMARY", picture.content[0].text)
            finally:
                store.close()


if __name__ == "__main__":
    unittest.main()
