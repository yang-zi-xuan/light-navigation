import asyncio
from contextlib import aclosing, asynccontextmanager
import struct
import unittest
from unittest.mock import patch

from agent_harness import g1_voice_capture as voice


SPEECH = struct.pack("<2h", 8192, -8192)
SILENCE = bytes(4)


class FixtureStream:
    def __init__(self):
        self.samples = []

    def accept_waveform(self, sample_rate, samples):
        assert sample_rate == 16_000
        self.samples.extend(samples)


class FixtureRecognizer:
    def __init__(self):
        self.streams = []

    def create_stream(self):
        stream = FixtureStream()
        self.streams.append(stream)
        return stream

    def is_ready(self, stream):
        return False

    def is_endpoint(self, stream):
        return stream.samples[-2:] == [0, 0]

    def get_result(self, stream):
        return "你好" if min(stream.samples) < 0 else ""

    def reset(self, stream):
        stream.samples.clear()


def source(*frames):
    @asynccontextmanager
    async def open_source(_device):
        queue = iter(frames)

        async def read():
            frame = next(queue, None)
            if frame is None:
                await asyncio.Future()
            return frame

        yield read

    return open_source


class CaptureTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.capture = voice.Capture("missing-model-dir", usb_device="plughw:CARD=test,DEV=0")
        self.addAsyncCleanup(self.capture.close)
        self.recognizer = FixtureRecognizer()

        def load():
            self.capture._recognizer = self.recognizer
            return True

        self.capture._load_recognizer = load
        await self.capture.start()

    async def test_valid_g1_audio_is_transcribed_as_a_new_turn(self):
        with patch.object(voice, "g1_pcm", source(b"bad", SPEECH, SILENCE)):
            first = await self.capture.listen(1)
            second = await self.capture.listen(1)
        self.assertEqual(first, {"ok": True, "status": "heard", "text": "你好", "source": "g1_mic"})
        self.assertEqual(second, first)
        self.assertEqual(len(self.recognizer.streams), 2)
        self.assertEqual(self.recognizer.streams[0].samples[:2], [.25, -.25])

    async def test_flat_g1_audio_falls_back_to_usb(self):
        with (patch.object(voice, "g1_pcm", source(SILENCE, SILENCE)),
              patch.object(voice, "usb_pcm", source(SPEECH, SILENCE)),
              patch.object(voice, "G1_SIGNAL_TIMEOUT_S", .02)):
            result = await self.capture.listen(1)
        self.assertEqual(result["source"], "usb_mic")
        self.assertEqual(result["text"], "你好")

    async def test_no_audio_is_distinct_from_no_complete_speech(self):
        self.capture.usb_device = None
        with patch.object(voice, "g1_pcm", source()):
            result = await self.capture.listen(.05)
        self.assertEqual(result["error"], "audio_unavailable")
        with patch.object(voice, "g1_pcm", source(SPEECH)):
            result = await self.capture.listen(.05)
        self.assertEqual(result["error"], "timeout")

    async def test_cancel_closes_capture_and_releases_exclusivity(self):
        opened, closed = asyncio.Event(), asyncio.Event()

        @asynccontextmanager
        async def open_source(interface):
            async def read():
                opened.set()
                await asyncio.Future()

            try:
                yield read
            finally:
                closed.set()

        with patch.object(voice, "g1_pcm", open_source):
            task = asyncio.create_task(self.capture.listen(1))
            await asyncio.wait_for(opened.wait(), timeout=.5)
            self.assertEqual((await self.capture.listen(1))["error"], "busy")
            task.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await task
            self.assertTrue(closed.is_set())
        with patch.object(voice, "g1_pcm", source(SPEECH, SILENCE)):
            self.assertTrue((await self.capture.listen(1))["ok"])

    async def test_missing_model_leaves_capture_unavailable(self):
        capture = voice.Capture("missing-model-dir")
        self.addAsyncCleanup(capture.close)
        self.assertFalse(await capture.start())
        self.assertEqual((await capture.listen(1))["error"], "asr_unavailable")

    async def test_live_session_shares_its_microphone_with_listen_tool(self):
        speech = SPEECH * (voice.REALTIME_FRAME_BYTES // len(SPEECH))
        silence = bytes(voice.REALTIME_FRAME_BYTES)
        fake_source = source(speech, silence)
        with patch.object(voice, "g1_pcm", side_effect=fake_source) as opened:
            async with self.capture.realtime() as live, aclosing(live.frames()) as frames:
                task = asyncio.create_task(self.capture.listen(1))
                try:
                    async with asyncio.timeout(.5):
                        while live.sink is None:
                            await asyncio.sleep(.001)
                    self.assertEqual(await anext(frames), (speech, False))
                    self.assertEqual(await anext(frames), (silence, False))
                    self.assertEqual(await task, {"ok": True, "status": "heard", "text": "你好", "source": "g1_mic"})
                finally:
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)
            opened.assert_called_once_with("eth0")
