"""Real stdio/SQLite integration without an Agent, provider, camera, or robot."""
import base64
import io
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest

from agent_harness.memory_store import MemoryStore

try:
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client
    from PIL import Image
except ModuleNotFoundError as exc:
    if exc.name not in {"mcp", "PIL"}:
        raise
    stdio_client = None


ROOT = Path(__file__).resolve().parents[1]


def protocol(result):
    return result.model_dump(by_alias=True)


def text_payload(result):
    return json.loads(next(part["text"] for part in protocol(result)["content"] if part["type"] == "text"))


def process_for(**archive_environment):
    # Limit inherited settings to interpreter and process essentials.
    essentials = ("PATH", "SYSTEMROOT", "WINDIR", "TEMP", "TMP", "LANG", "LC_ALL", "LD_LIBRARY_PATH", "PYTHONPATH")
    child_env = {name: os.environ[name] for name in essentials if name in os.environ}
    child_env.update(PYTHONUTF8="1", PYTHONUNBUFFERED="1", **archive_environment)
    return StdioServerParameters(command=sys.executable, args=["-m", "agent_harness.memory_mcp"],
                                 cwd=str(ROOT), env=child_env)


@unittest.skipIf(stdio_client is None, "MCP SDK/Pillow are unavailable in this environment")
class MemoryStdioTests(unittest.IsolatedAsyncioTestCase):
    async def test_service_starts_and_lists_tasks_without_pinned_task_environment(self):
        with tempfile.TemporaryDirectory() as temporary:
            process = process_for(ASTRA_TASK_ARCHIVE_ROOT=temporary, ASTRA_DECISION_LOG_DIR=temporary,
                                  VLN_MEMORY_TASK_ID="")
            async with stdio_client(process) as (read, write), ClientSession(
                read, write, read_timeout_seconds=20.0,
            ) as client:
                initialized = await client.initialize()
                self.assertEqual(initialized.server_info.name, "astra-task-archive")
                overview = text_payload(await client.call_tool("archive_overview", {}))
                self.assertEqual(overview, {"ok": True, "tasks": [], "next_offset": None})

    async def test_actual_stdio_preserves_pages_images_and_current_task_boundary(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary) / "current_run"
            writer = MemoryStore(directory, "stdio_current_task")
            other = MemoryStore(Path(temporary) / "other_run", "stdio_other_task")
            try:
                original_text = "当前任务完整原文，保留换行和空白🚶\n  " * 1800
                self.assertGreater(len(original_text), 20000)
                text_id = writer.add_record("model_response", original_text, cycle=1, source="offline_fixture")
                jpeg = io.BytesIO()
                Image.new("RGB", (8, 6), (37, 108, 185)).save(jpeg, format="JPEG", quality=91)
                original_jpeg = jpeg.getvalue()
                image_record = writer.add_record("tool_result", {
                    "type": "image", "mimeType": "image/jpeg",
                    "data": base64.b64encode(original_jpeg).decode("ascii"),
                }, cycle=1, source="offline_camera_fixture", batch=1, call_id="stdio_image_call")
                image_id = writer.get_record(image_record)["image_ids"][0]
                foreign_record = other.add_record("model_response", "another task's private record")
                foreign_image_record = other.add_record("tool_result", {
                    "type": "image", "mimeType": "image/jpeg",
                    "data": base64.b64encode(original_jpeg).decode("ascii"),
                })
                foreign_image = other.get_record(foreign_image_record)["image_ids"][0]

                process = process_for(VLN_MEMORY_DIR=str(directory), VLN_MEMORY_TASK_ID=writer.task_id)
                self.assertNotIn("OPENAI_API_KEY", process.env)
                async with stdio_client(process) as (read, write), ClientSession(
                    read, write, read_timeout_seconds=20.0,
                ) as server:
                    initialized = await server.initialize()
                    self.assertEqual(initialized.server_info.name, "astra-task-archive")
                    tools = (await server.list_tools()).tools
                    self.assertEqual({tool.name for tool in tools},
                                     {"archive_overview", "archive_list", "archive_read", "archive_read_image"})
                    overview = text_payload(await server.call_tool("archive_overview", {}))
                    self.assertEqual(overview["task_id"], writer.task_id)
                    self.assertEqual(overview["counts"]["records"], 2)

                    offset, pages = 0, []
                    while True:
                        response = await server.call_tool("archive_read", {"record_id": text_id, "offset": offset, "limit": 13000})
                        self.assertFalse(protocol(response).get("isError", False))
                        page = text_payload(response)
                        self.assertEqual(page["total_chars"], len(original_text))
                        pages.append(page["text"])
                        if page["next_offset"] is None:
                            break
                        offset = page["next_offset"]
                    self.assertGreater(len(pages), 1)
                    self.assertEqual("".join(pages), original_text)

                    response = await server.call_tool("archive_read_image", {"image_id": image_id})
                    wire = protocol(response)
                    metadata = text_payload(response)
                    image = next(part for part in wire["content"] if part["type"] == "image")
                    self.assertEqual(base64.b64decode(image["data"]), original_jpeg)
                    self.assertEqual(image["mimeType"], "image/jpeg")
                    self.assertEqual((metadata["source"], metadata["cycle"], metadata["batch"], metadata["call_id"]),
                                     ("offline_camera_fixture", 1, 1, "stdio_image_call"))

                    # Keep the writer open while the subprocess has a read-only
                    # SQLite connection; new commits must become visible.
                    late_id = writer.add_record("tool_result", "committed after stdio initialization", cycle=2)
                    late = text_payload(await server.call_tool("archive_read", {"record_id": late_id}))
                    self.assertEqual(late["text"], "committed after stdio initialization")

                    for name, arguments in (
                        ("archive_read", {"record_id": foreign_record}),
                        ("archive_read", {"record_id": "rec_" + "0" * 32}),
                        ("archive_read_image", {"image_id": foreign_image}),
                        ("archive_read", {"record_id": text_id, "task_id": other.task_id}),
                    ):
                        with self.subTest(name=name, arguments=arguments):
                            result = await server.call_tool(name, arguments)
                            self.assertTrue(protocol(result).get("isError", False))
                    self.assertEqual(writer.get_record(text_id)["content"], original_text)
                    self.assertEqual(writer.overview()["counts"]["records"], 3)
            finally:
                other.close()
                writer.close()


if __name__ == "__main__":
    unittest.main()
