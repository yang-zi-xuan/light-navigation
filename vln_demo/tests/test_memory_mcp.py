import base64
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from agent_harness.memory_store import MemoryStore
from agent_harness.navigation_manual import section, tool_description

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

    async def test_exactly_four_readonly_tools_and_budget_description(self):
        tools = (await memory_mcp.list_tools(None, None)).tools
        self.assertEqual({tool.name for tool in tools}, {"memory_overview", "memory_list", "memory_read", "memory_read_image"})
        self.assertIn('读取记忆计信息批次', section('记忆与归档'))
        self.assertIn('自动归档不计', section('兼容入口'))
        for tool in tools:
            schema = tool.model_dump(by_alias=True)["inputSchema"]
            self.assertEqual(tool.description, tool_description(tool.name))
            self.assertFalse(schema["additionalProperties"])
            self.assertNotIn("path", schema["properties"])
            self.assertNotIn("task_id", schema["properties"])

    async def test_list_overview_and_exact_text_pagination_without_write(self):
        record_id = self.writer.add_record("model_response", "原文\n" * 10000, cycle=2, source="astra", refs=["source_id"])
        overview = json.loads((await self.invoke("memory_overview")).content[0].text)
        self.assertEqual(overview["counts"]["records"], 1)
        listing = json.loads((await self.invoke("memory_list", cycle=2, source="astra")).content[0].text)
        self.assertEqual(listing["records"][0]["record_id"], record_id)
        result = await self.invoke("memory_read", record_id=record_id, offset=2, limit=7)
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
        result = await self.invoke("memory_read_image", image_id=image_id)
        metadata = json.loads(result.content[0].text)
        self.assertEqual((metadata["source"], metadata["cycle"], metadata["batch"], metadata["call_id"]),
                         ("observe_phone_image_hd", 3, 2, "call_9"))
        self.assertEqual([part.type for part in result.content], ["text", "image"])
        self.assertEqual(base64.b64decode(result.content[1].data), payload)

    async def test_no_cross_task_access_or_arbitrary_directory_override(self):
        for name, arguments in (("memory_overview", {"directory": "/tmp/old"}),
                                ("memory_list", {"task_id": "old_task"}),
                                ("memory_read", {"record_id": "../../private"}),
                                ("memory_read_image", {"image_id": "../../private"})):
            with self.subTest(name=name):
                result = await self.invoke(name, **arguments)
                self.assert_mcp_error(result)
        with patch.dict(os.environ, {"VLN_MEMORY_TASK_ID": "old_task"}):
            self.assert_mcp_error(await self.invoke("memory_overview"))

    async def test_missing_configuration_invalid_paging_and_missing_ids_fail_cleanly(self):
        for name, arguments in (("memory_list", {"limit": 0}), ("memory_list", {"offset": -1}),
                                ("memory_read", {}), ("memory_read_image", {}), ("not_a_tool", {})):
            with self.subTest(name=name, arguments=arguments):
                result = await self.invoke(name, **arguments)
                self.assert_mcp_error(result)
                self.assertNotIn(str(self.directory), result.content[0].text)
        with patch.dict(os.environ, {"VLN_MEMORY_DIR": ""}):
            self.assert_mcp_error(await self.invoke("memory_overview"))


if __name__ == "__main__":
    unittest.main()
