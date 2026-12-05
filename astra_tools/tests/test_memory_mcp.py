import base64
import hashlib
from io import BytesIO
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from PIL import Image

from agent_harness.information_archive import InformationArchive
from agent_harness.memory_store import MemoryStore

try:
    from agent_harness import memory_mcp
except ModuleNotFoundError as exc:
    if exc.name != "mcp":
        raise
    memory_mcp = None


@unittest.skipIf(memory_mcp is None, "MCP package is not installed in this test environment")
class MemoryMcpTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name) / "run"
        self.writer = MemoryStore(self.directory, "task_live")
        self.addCleanup(self.writer.close)
        self.reader = MemoryStore.open_readonly(self.directory, "task_live")
        self.addCleanup(self.reader.close)
        self.stub = patch.object(memory_mcp, "_memory", self.reader)
        self.stub.start()
        self.addCleanup(self.stub.stop)
        self.environment = patch.dict(os.environ, {"VLN_MEMORY_DIR": str(self.directory), "VLN_MEMORY_TASK_ID": "task_live"})
        self.environment.start()
        self.addCleanup(self.environment.stop)

    async def invoke(self, name, **arguments):
        return await memory_mcp.call_tool(None, SimpleNamespace(name=name, arguments=arguments))

    def assert_mcp_error(self, result):
        # MCP model attribute names differ across SDK releases; the serialized
        # protocol aliases remain inputSchema/isError in both versions.
        self.assertTrue(result.model_dump(by_alias=True).get("isError", False))

    async def test_exactly_four_readonly_tools(self):
        tools = (await memory_mcp.list_tools(None, None)).tools
        self.assertEqual({tool.name for tool in tools}, {"archive_overview", "archive_list", "archive_read", "archive_read_image"})
        for tool in tools:
            schema = tool.model_dump(by_alias=True)["inputSchema"]
            self.assertTrue(tool.description)
            self.assertFalse(schema["additionalProperties"])
            self.assertNotIn("path", schema["properties"])
            self.assertIn("task_id", schema["properties"])

    async def test_list_overview_and_exact_text_pagination_without_write(self):
        record_id = self.writer.add_record("model_response", "原文\n" * 10000, cycle=2, source="astra", refs=["source_id"])
        overview = json.loads((await self.invoke("archive_overview")).content[0].text)
        self.assertEqual(overview["counts"]["records"], 1)
        listing = json.loads((await self.invoke("archive_list", cycle=2, source="astra")).content[0].text)
        self.assertEqual(listing["records"][0]["record_id"], record_id)
        result = await self.invoke("archive_read", record_id=record_id, offset=2, limit=7)
        data = json.loads(result.content[0].text)
        self.assertEqual(data["text"], ("原文\n" * 10000)[2:9])
        self.assertEqual(data["refs"], ["source_id"])
        self.assertEqual(self.writer.overview()["counts"]["records"], 1)
        self.assertTrue(self.reader.readonly)

    async def test_read_image_returns_original_bytes_and_source_metadata(self):
        payload = b"original jpeg\x00\xff"
        record_id = self.writer.add_record("tool_result", {"type": "image", "data": base64.b64encode(payload).decode("ascii"),
                                                           "mimeType": "image/jpeg"}, cycle=3, source="observe_phone_image_hd", batch=2, call_id="call_9")
        image_id = self.writer.get_record(record_id)["image_ids"][0]
        result = await self.invoke("archive_read_image", image_id=image_id)
        metadata = json.loads(result.content[0].text)
        self.assertEqual((metadata["source"], metadata["cycle"], metadata["batch"], metadata["call_id"]),
                         ("observe_phone_image_hd", 3, 2, "call_9"))
        self.assertEqual([part.type for part in result.content], ["text", "image"])
        self.assertEqual(base64.b64decode(result.content[1].data), payload)

    async def test_no_cross_task_access_or_arbitrary_directory_override(self):
        for name, arguments in (("archive_overview", {"directory": "/tmp/old"}),
                                ("archive_list", {"task_id": "old_task"}),
                                ("archive_read", {"record_id": "../../private"}),
                                ("archive_read_image", {"image_id": "../../private"})):
            with self.subTest(name=name):
                result = await self.invoke(name, **arguments)
                self.assert_mcp_error(result)
        with patch.dict(os.environ, {"VLN_MEMORY_TASK_ID": "old_task"}):
            self.assert_mcp_error(await self.invoke("archive_overview"))

    async def test_missing_configuration_invalid_paging_and_missing_ids_fail_cleanly(self):
        for name, arguments in (("archive_list", {"limit": 0}), ("archive_list", {"offset": -1}),
                                ("archive_read", {}), ("archive_read_image", {}), ("memory_overview", {})):
            with self.subTest(name=name, arguments=arguments):
                result = await self.invoke(name, **arguments)
                self.assert_mcp_error(result)
                self.assertNotIn(str(self.directory), result.content[0].text)
        with patch.dict(os.environ, {"VLN_MEMORY_DIR": ""}):
            self.assert_mcp_error(await self.invoke("archive_overview"))


@unittest.skipIf(memory_mcp is None, "MCP package is not installed")
class HistoricalArchiveTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        archive_root = tempfile.TemporaryDirectory()
        self.addCleanup(archive_root.cleanup)
        self.root = Path(archive_root.name)
        environment = patch.dict(os.environ, {
            "ASTRA_TASK_ARCHIVE_ROOT": str(self.root),
            "ASTRA_DECISION_LOG_DIR": str(self.root / "decision-logs"),
            "VLN_MEMORY_TASK_ID": "",
            "VLN_MEMORY_DIR": "",
        })
        environment.start()
        self.addCleanup(environment.stop)

    async def read(self, name, **arguments):
        response = await memory_mcp.call_tool(None, SimpleNamespace(name=name, arguments=arguments))
        self.assertFalse(response.is_error, response.content)
        return json.loads(response.content[0].text), response.content[1:]

    async def test_legacy_task_is_discovered_and_read_by_id_or_directory_name(self):
        writer = MemoryStore(self.root / "old-run" / "memory" / "saved-task", "original_task_id")
        self.addCleanup(writer.close)
        record_id = writer.add_record("tool_result", "历史原文")
        recent_id = writer.add_record("tool_result", "近期原文")

        overview, _ = await self.read("archive_overview")
        self.assertEqual(overview["tasks"], [
            {"task_id": "original_task_id", "name": "saved-task", "format": "sqlite"},
        ])
        listing, _ = await self.read("archive_list", task_id="saved-task")
        self.assertEqual(listing["records"][0]["record_id"], record_id)
        recent, _ = await self.read("archive_overview", task_id="saved-task", limit=1)
        self.assertEqual(recent["recent"][0]["record_id"], recent_id)
        earlier, _ = await self.read("archive_overview", task_id="saved-task", offset=recent["next_offset"], limit=1)
        self.assertEqual(earlier["recent"][0]["record_id"], record_id)
        record, _ = await self.read("archive_read", task_id="original_task_id", record_id=record_id)
        self.assertEqual(record["text"], "历史原文")

    async def test_information_archive_preserves_record_and_image_bytes(self):
        archive = InformationArchive(self.root)
        self.addCleanup(archive.close)
        stream = BytesIO()
        Image.new("RGB", (2, 2), "red").save(stream, format="JPEG")
        image = stream.getvalue()
        description = archive.enqueue({
            "observation_id": "observation-1", "task_id": "current-task", "tool": "robot_observe",
            "arguments": {"sources": ["phone"]}, "result": {"ok": True},
            "requested_ns": 10, "returned_ns": 11,
            "images": [{"source": "phone", "mime_type": "image/jpeg", "image_index": 0,
                        "data": base64.b64encode(image).decode("ascii")}],
        })
        archive.close()
        record_bytes = Path(description["record_path"]).read_bytes()

        overview, _ = await self.read("archive_overview")
        task = overview["tasks"][0]
        self.assertEqual(task["task_id"], "current-task")
        listing, _ = await self.read("archive_list", task_id=task["name"])
        row = listing["records"][0]
        record, _ = await self.read("archive_read", task_id=task["task_id"], record_id=row["record_id"])
        self.assertEqual(record["text"].encode("utf-8"), record_bytes)
        metadata, images = await self.read("archive_read_image", task_id=task["task_id"], image_id=row["image_ids"][0])
        self.assertEqual(metadata["source"], "phone")
        self.assertEqual(base64.b64decode(images[0].data), image)

    async def test_journal_history_groups_models_and_observations_by_task(self):
        task_id = "conversation-with-navigation"
        started_at = 1796478121000000000
        suffix = hashlib.sha256(task_id.encode("utf-8")).hexdigest()[:12]
        folder = f"2026-12-05_21-42-01_{suffix}"
        png = BytesIO()
        Image.new("L", (3, 2), 37).save(png, format="PNG")
        original_png = png.getvalue()

        def save_observation(directory, observation_id, returned_ns):
            directory.mkdir(parents=True)
            (directory / "depth.png").write_bytes(original_png)
            record = {
                "kind": "information", "observation_id": observation_id, "task_id": task_id,
                "task_started_at_ns": started_at, "returned_ns": returned_ns, "tool": "navigation_observe",
                "images": [{"source": "depth", "mime_type": "image/png", "image_index": 0,
                            "path": str(directory / "depth.png"), "status": "saved"}],
            }
            (directory / "observation.json").write_text(json.dumps(record), encoding="utf-8")

        root = self.root / "decision-logs"
        save_observation(root / "codex" / folder / "提取信息", "observation-new", started_at + 1)
        save_observation(self.root / "old-task-folder" / "提取信息", "observation-old", started_at - 1)
        events = {}
        for sequence, (model, event) in enumerate((
            ("codex", "tool.completed"), ("lightnav", "lightnav.inference.finished"),
            ("ros_bridge", "lightnav.request.state"),
        ), start=2):
            directory = root / model / folder
            directory.mkdir(parents=True, exist_ok=True)
            record = {"task_id": task_id, "task_started_at_ns": started_at, "timestamp_ns": started_at + sequence,
                      "request_id": "request-1", "archive_model": model, "seq": sequence, "stream_id": f"stream-{model}",
                      "event": event}
            if model in ("codex", "lightnav"):
                (directory / "part.images").mkdir()
                (directory / "part.images" / "01.png").write_bytes(original_png)
                record.update(image_archive_status="saved", image_paths=["part.images/01.png"],
                              image_mime_types=["image/png"])
            if model == "codex":
                record["images"] = [{"source": "depth", "mime_type": "image/png", "image_index": 0}]
            if model == "lightnav":
                record.update(image_sources=["depth"], frame_stamps_ns=[58])
            events[model] = json.dumps(record)
            (directory / "part.jsonl").write_text(events[model] + "\n" + '{"incomplete":', encoding="utf-8")

        overview, _ = await self.read("archive_overview")
        self.assertEqual(overview["tasks"], [{
            "task_id": task_id, "name": folder, "format": "journal", "models": ["codex", "lightnav", "ros_bridge"],
            "task_started_at_ns": started_at,
        }])
        recent, _ = await self.read("archive_overview", task_id=task_id)
        self.assertEqual(recent["counts"], {"records": 5, "images": 4, "by_kind": {"information": 2, "journal": 3}})
        listing, _ = await self.read("archive_list", task_id="old-task-folder", source="lightnav")
        row, = listing["records"]
        self.assertEqual((row["event"], row["archive_model"], row["request_id"]),
                         ("lightnav.inference.finished", "lightnav", "request-1"))
        logged, _ = await self.read("archive_read", task_id=folder, record_id=row["record_id"])
        self.assertEqual(logged["text"], events["lightnav"])
        image, content = await self.read("archive_read_image", task_id=folder, image_id=row["image_ids"][0])
        self.assertEqual((image["archive_model"], image["source"], image["stamp_ns"]), ("lightnav", "depth", 58))
        self.assertEqual(content[0].model_dump(by_alias=True)["mimeType"], "image/png")
        self.assertEqual(base64.b64decode(content[0].data), original_png)
        image, content = await self.read("archive_read_image", task_id=folder, image_id="observation-new:0")
        self.assertEqual(image["archive_model"], "codex")
        self.assertEqual(base64.b64decode(content[0].data), original_png)
        image, _ = await self.read("archive_read_image", task_id=folder, image_id="journal:stream-codex:2:0")
        self.assertEqual(image["source"], "depth")

        # A journal path is local to its task, even when it looks like an archived image.
        directory = root / "lightnav" / folder
        (directory.parent / "other.png").write_bytes(original_png)
        record = json.loads(events["lightnav"])
        record.update(seq=99, image_paths=["../other.png"])
        (directory / "other.jsonl").write_text(json.dumps(record) + "\n", encoding="utf-8")
        invalid = await memory_mcp.call_tool(None, SimpleNamespace(name="archive_read_image", arguments={
            "task_id": task_id, "image_id": "journal:stream-lightnav:99:0",
        }))
        self.assertTrue(invalid.is_error)


if __name__ == "__main__":
    unittest.main()
