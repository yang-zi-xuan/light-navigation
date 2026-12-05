"""Focused service tests with no microphone, SDK, or speaker access."""
import asyncio
from contextlib import closing
from pathlib import Path
import sqlite3
import sys
import tempfile
import unittest

from agent_harness.g1_voice_protocol import dump_json_line, load_json_line
from agent_harness.g1_voice_service import NativeSpeaker, VoiceService, serve


class FakeCapture:
    def __init__(self):
        self.started = asyncio.Event()
        self.released = asyncio.Event()
        self.finish = asyncio.Event()

    async def start(self):
        return True

    async def listen(self, timeout_s):
        self.started.set()
        try:
            await self.finish.wait()
            return {"ok": True, "status": "heard", "text": "你好", "source": "g1_mic"}
        finally:
            self.released.set()

    async def close(self):
        pass


class FakeSpeaker:
    def __init__(self):
        self.calls = []
        self.started = asyncio.Event()
        self.finish = asyncio.Event()

    async def speak(self, text):
        self.calls.append(text)
        self.started.set()
        await self.finish.wait()
        return {"ok": True, "status": "accepted"}

    async def close(self):
        pass


class ReceiptTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "test.sqlite3"
        self.speaker = FakeSpeaker()
        self.service = VoiceService(FakeCapture(), self.speaker, self.path)
        self.addAsyncCleanup(self.service.close)

    async def test_one_submission_during_contention_and_after_restart(self):
        first = asyncio.create_task(self.service.speak("one", "机器人您好"))
        await asyncio.wait_for(self.speaker.started.wait(), 1)
        retry = asyncio.create_task(self.service.speak("one", "机器人您好"))
        self.assertEqual((await self.service.speak("one", "不同内容"))["error"], "request_id_conflict")
        self.assertEqual((await self.service.speak("other", "机器人您好"))["error"], "busy")
        first.cancel()
        await asyncio.gather(first, return_exceptions=True)
        self.speaker.finish.set()
        result = await asyncio.wait_for(retry, 1)
        self.assertEqual(result, {"ok": True, "status": "accepted", "request_id": "one"})
        self.assertEqual(self.speaker.calls, ["机器人您好"])
        restarted = FakeSpeaker()
        second = VoiceService(FakeCapture(), restarted, self.path)
        self.addAsyncCleanup(second.close)
        self.assertEqual(await second.speak("one", "机器人您好"), result)
        self.assertEqual(restarted.calls, [])
        with closing(sqlite3.connect(self.path)) as journal:
            columns = journal.execute("SELECT * FROM speech_requests WHERE request_id='one'").fetchone()
            self.assertNotIn("机器人您好", repr(columns))

    async def test_interrupted_submission_is_never_replayed(self):
        request = asyncio.create_task(self.service.speak("pending", "发送后进程中断"))
        await asyncio.wait_for(self.speaker.started.wait(), 1)
        self.service.pending_speech[2].cancel()
        await asyncio.gather(request, return_exceptions=True)
        second = VoiceService(FakeCapture(), FakeSpeaker(), self.path)
        self.addAsyncCleanup(second.close)
        result = await second.speak("pending", "发送后进程中断")
        self.assertEqual(result["status"], "outcome_unknown")
        self.assertEqual(second.speaker.calls, [])

    async def test_native_helper_keeps_session_and_labels_timeout_uncertain(self):
        speaker = NativeSpeaker(sys.executable, "eth0")
        self.addAsyncCleanup(speaker.close)
        speaker.command = (sys.executable, "-u", "-c",
                           "import json,sys\n"
                           "for line in sys.stdin:\n"
                           " value=json.loads(line)['text']\n"
                           " print(json.dumps({'code':3104 if value=='timeout' else 0}))\n")
        self.assertEqual(await speaker.speak("中文播报"), {"ok": True, "status": "accepted"})
        process = speaker.process
        result = await speaker.speak("timeout")
        self.assertIs(speaker.process, process)
        self.assertEqual(result["status"], "outcome_unknown")
        self.assertEqual(result["sdk_code"], 3104)


@unittest.skipUnless(sys.platform.startswith("linux"), "requires Linux Unix socket credentials")
class SocketTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix="g1-voice-")
        self.addCleanup(self.directory.cleanup)
        state = Path(self.directory.name) / "state"
        self.path = Path(self.directory.name) / "voice.sock"
        self.capture = FakeCapture()
        self.speaker = FakeSpeaker()
        self.stop = asyncio.Event()
        self.serving = asyncio.create_task(serve(self.path, state, self.capture, self.speaker, self.stop))
        self.addAsyncCleanup(self.shutdown)
        async with asyncio.timeout(2):
            while True:
                if self.serving.done():
                    self.serving.result()
                    self.fail("server exited before listening")
                try:
                    _, writer = await asyncio.open_unix_connection(self.path)
                    writer.close()
                    await writer.wait_closed()
                    break
                except (FileNotFoundError, ConnectionRefusedError):
                    await asyncio.sleep(.01)

    async def shutdown(self):
        self.stop.set()
        await asyncio.wait_for(self.serving, 2)
        self.assertFalse(self.path.exists())

    async def start_request(self, request):
        reader, writer = await asyncio.open_unix_connection(self.path)
        writer.write(dump_json_line(request))
        await writer.drain()
        return reader, writer

    async def test_owner_socket_is_private(self):
        self.assertEqual(self.path.stat().st_mode & 0o777, 0o600)
        other_state = Path(self.directory.name) / "other-state"
        with self.assertRaisesRegex(OSError, "already owns"):
            await serve(self.path, other_state, self.capture, self.speaker, self.stop)

    async def test_disconnect_ends_listening_and_releases_next_request(self):
        _, owner = await self.start_request({"op": "listen", "timeout_s": 5})
        try:
            await asyncio.wait_for(self.capture.started.wait(), 1)
            reader, other = await self.start_request({"op": "listen"})
            try:
                self.assertEqual(load_json_line(await reader.readline())["status"], "busy")
            finally:
                other.close()
                await other.wait_closed()
        finally:
            owner.close()
            await owner.wait_closed()
        await asyncio.wait_for(self.capture.released.wait(), 1)
        self.capture.finish.set()
        reader, successor = await self.start_request({"op": "listen"})
        try:
            self.assertEqual(load_json_line(await reader.readline())["text"], "你好")
        finally:
            successor.close()
            await successor.wait_closed()


if __name__ == "__main__":
    unittest.main()
