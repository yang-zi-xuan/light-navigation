"""Speech tool contract tests with a fake voice service."""
import asyncio
import json
from pathlib import Path
import sys
import tempfile
import unittest

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from agent_harness.g1_voice_mcp import request_service
from agent_harness.g1_voice_protocol import (
    MAX_MESSAGE_BYTES,
    dump_json_line,
    load_json_line,
    validate_request,
    tool_request,
)


ROOT = Path(__file__).resolve().parents[1]
HAS_UNIX_SOCKETS = hasattr(asyncio, "open_unix_connection")


class ProtocolTests(unittest.TestCase):
    def test_argument_bounds_and_utf8(self):
        self.assertEqual(validate_request({"op": "listen"}), {"op": "listen", "timeout_s": 8.0})
        self.assertEqual(tool_request("voice_listen", {}), {"op": "listen", "timeout_s": 8.0})
        with self.assertRaisesRegex(ValueError, "unknown_tool"):
            tool_request("robot_listen", {})
        for value in (True, None, "8", 0.99, 30.1, float("nan"), float("inf")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                tool_request("voice_listen", {"timeout_s": value})
        for text in ("　\n", "嗯" * 201, "说\0话", "\ud800"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                tool_request("voice_speak", {"text": text, "request_id": "reply"})
        for request_id in ("", "\n", "reply\n", "a" * 129):
            with self.subTest(request_id=request_id), self.assertRaises(ValueError):
                tool_request("voice_speak", {"text": "你好", "request_id": request_id})
        payload = {"op": "speak", "text": "你好。\n测试。", "request_id": "reply"}
        self.assertEqual(validate_request(load_json_line(dump_json_line(payload))), payload)

    def test_malformed_frames(self):
        for line in (b"[]\n", b"{}\r", b'{"timeout_s":NaN}\n', b"\xff\n", b" " * MAX_MESSAGE_BYTES + b"\n"):
            with self.subTest(size=len(line)), self.assertRaises(ValueError):
                load_json_line(line)


@unittest.skipUnless(HAS_UNIX_SOCKETS, "voice service uses a Linux Unix socket")
class StdioTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.socket_path = str(Path(directory.name) / "voice.sock")
        self.messages = []
        self.received = asyncio.Event()
        self.disconnected = asyncio.Event()
        self.drop_speak = False
        self.hold_listen = False
        self.listen_reply = {"ok": True, "status": "heard", "text": "现在是什么运控模式？", "source": "usb_mic"}
        self.server = await asyncio.start_unix_server(self.fake_service, self.socket_path)
        self.addAsyncCleanup(self.close_server)

    async def close_server(self):
        self.server.close()
        await self.server.wait_closed()

    async def fake_service(self, reader, writer):
        try:
            message = load_json_line(await reader.readline())
            self.messages.append(message)
            self.received.set()
            if message["op"] == "listen":
                if self.hold_listen:
                    await reader.read()
                    self.disconnected.set()
                    return
                reply = self.listen_reply
            else:
                if self.drop_speak:
                    return
                reply = {"ok": True, "status": "accepted", "request_id": message["request_id"]}
            writer.write(dump_json_line(reply))
            await writer.drain()
        finally:
            writer.close()
            await writer.wait_closed()

    def stdio_parameters(self):
        return StdioServerParameters(
            command=sys.executable,
            args=["-m", "agent_harness.g1_voice_mcp", "--socket", self.socket_path],
            cwd=str(ROOT),
        )

    async def test_model_lists_and_calls_exactly_two_tools(self):
        async with stdio_client(self.stdio_parameters()) as (read, write):
            async with ClientSession(read, write) as client:
                initialized = await client.initialize()
                self.assertEqual(initialized.server_info.name, "astra-voice")
                tools = await client.list_tools()
                self.assertCountEqual([tool.name for tool in tools.tools], ["voice_listen", "voice_speak"])
                result = await client.call_tool("voice_listen", {})
                self.assertFalse(result.is_error)
                self.assertEqual(result.structured_content, self.listen_reply)
                self.assertEqual(json.loads(result.content[0].text), self.listen_reply)

                self.listen_reply = {"ok": False, "error": "audio_unavailable"}
                unavailable = await client.call_tool("voice_listen", {"timeout_s": 2})
                self.assertTrue(unavailable.is_error)
                self.assertEqual(unavailable.structured_content, self.listen_reply)

                accepted = await client.call_tool("voice_speak", {"text": "当前是待机模式。", "request_id": "answer-1"})
                self.assertFalse(accepted.is_error)
                self.assertEqual(accepted.structured_content["status"], "accepted")
        self.assertEqual(self.messages, [
            {"op": "listen", "timeout_s": 8.0},
            {"op": "listen", "timeout_s": 2.0},
            {"op": "speak", "text": "当前是待机模式。", "request_id": "answer-1"},
        ])

    async def test_listener_cancellation_closes_service_socket(self):
        self.hold_listen = True
        call = asyncio.create_task(request_service(self.socket_path, {"op": "listen", "timeout_s": 8}))
        await asyncio.wait_for(self.received.wait(), 2)
        call.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await call
        await asyncio.wait_for(self.disconnected.wait(), 2)

    async def test_unacknowledged_speech_after_send_is_unknown(self):
        self.drop_speak = True
        result = await request_service(self.socket_path, {"op": "speak", "text": "你好", "request_id": "answer-2"})
        self.assertEqual(result, {"ok": False, "status": "outcome_unknown",
                                  "error": "outcome_unknown", "request_id": "answer-2"})
        self.assertEqual(len(self.messages), 1)
