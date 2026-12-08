import asyncio
import base64
from contextlib import aclosing, asynccontextmanager
import struct
import unittest
from unittest.mock import patch

from agent_harness import g1_voice_capture as capture
from agent_harness.g1_voice_protocol import dump_json_line, load_json_line
from agent_harness.realtime_audio import Downsample24k, RealtimeAudio, RealtimePlayback, serve_realtime


PACKET = struct.pack("<320h", *([500, -500] * 160))
DOWNLINK = struct.pack("<1920h", *([1_000, 0, -1_000] * 640))


class DownsampleTests(unittest.TestCase):
    def test_chunking_preserves_phase_and_final_duration(self):
        pcm = struct.pack("<8h", 300, 0, -300, 600, 0, -600, 900, 300)
        expected = struct.pack("<5h", 200, -200, 400, -400, 700)
        for step in (1, 2, 4, len(pcm)):
            converter = Downsample24k()
            output = b"".join(converter.convert(pcm[pos:pos + step]) for pos in range(0, len(pcm), step))
            self.assertEqual(output + converter.finish(), expected)
            self.assertEqual(converter.finish(), b"")


class FakeSpeaker:
    def __init__(self):
        self.calls = asyncio.Queue()

    async def stream(self, stream_id, pcm):
        self.calls.put_nowait((stream_id, pcm))
        return {"ok": True}

    async def stop_stream(self):
        self.calls.put_nowait(("stop", None))
        return {"ok": True}


class AudioTests(unittest.IsolatedAsyncioTestCase):
    async def test_upload_bursts_keep_recent_ordered_speech(self):
        audio = RealtimeAudio("fixture")
        reader = asyncio.StreamReader()
        receiver = asyncio.create_task(audio._receive(reader))
        frames = [struct.pack("<H", i) * (len(PACKET) // 2) for i in range(502)]

        async def feed(items):
            for pcm in items:
                reader.feed_data(dump_json_line({"op": "microphone",
                                                  "pcm": base64.b64encode(pcm).decode("ascii")}))
            await asyncio.sleep(0)

        try:
            async with aclosing(audio.microphone()) as microphone:
                await feed(frames[:250])
                self.assertEqual(audio.metrics["client_mic_dropped"], 0)
                self.assertEqual([await anext(microphone) for _ in range(250)], frames[:250])
                await feed(frames[250:])
                self.assertEqual(audio.metrics["client_mic_dropped"], 2)
                self.assertEqual(audio.pending_mic_frames, 250)
                self.assertEqual([await anext(microphone) for _ in range(250)], frames[252:])
        finally:
            reader.feed_eof()
            await receiver

    async def next_call(self, speaker):
        return await asyncio.wait_for(speaker.calls.get(), 1)

    async def test_barge_in_discards_unsent_audio_and_stops_device(self):
        speaker = FakeSpeaker()
        async with RealtimePlayback(speaker, lambda message: None) as playback:
            playback.begin("first")
            playback.add("first", DOWNLINK * 4)
            stream_id, pcm = await self.next_call(speaker)
            self.assertEqual(len(pcm), 2_560)
            playback.cancel("first")
            playback.add("first", DOWNLINK)
            self.assertEqual(await self.next_call(speaker), ("stop", None))
            playback.begin("second")
            playback.add("second", DOWNLINK)
            next_stream, _ = await self.next_call(speaker)
            self.assertNotEqual(stream_id, next_stream)

    async def test_natural_end_keeps_reply_tail_when_next_reply_starts(self):
        speaker = FakeSpeaker()
        async with RealtimePlayback(speaker, lambda message: None) as playback:
            playback.begin("first")
            playback.add("first", DOWNLINK + DOWNLINK[:6])
            playback.end("first")
            playback.begin("next")
            playback.add("next", DOWNLINK)
            playback.end("next")
            stream_id, _ = await self.next_call(speaker)
            self.assertEqual(await self.next_call(speaker), (stream_id, struct.pack("<2h", 666, -667)))
            self.assertEqual(await self.next_call(speaker), ("stop", None))
            next_id, pcm = await self.next_call(speaker)
            self.assertNotEqual(stream_id, next_id)
            self.assertEqual(len(pcm), 2_560)

    async def test_microphone_frame_pacing_and_shared_samples(self):
        @asynccontextmanager
        async def source(_interface):
            sent = False

            async def receive():
                nonlocal sent
                if sent:
                    await asyncio.Future()
                sent = True
                return PACKET * 8

            yield receive

        microphone = capture.LiveMicrophone("fixture", None)
        loop = asyncio.get_running_loop()
        with patch.object(capture, "g1_pcm", source):
            async with aclosing(microphone.frames()) as frames, microphone.subscribe() as shared:
                self.assertEqual(await anext(frames), (PACKET, False))
                before = loop.time()
                self.assertEqual(await asyncio.wait_for(shared(), .1), PACKET)
                self.assertEqual(await anext(frames), (PACKET, False))
                self.assertGreaterEqual(loop.time() - before, .005)
                self.assertEqual(await asyncio.wait_for(shared(), .1), PACKET)

    async def test_local_duplex_socket_protocol(self):
        # Loopback TCP supplies the same stream interfaces on Windows and Linux.
        speaker = FakeSpeaker()
        disconnected = asyncio.Event()

        class Microphone:
            dropped_frames = 0

            async def frames(self):
                yield PACKET, False
                await asyncio.Future()

        class Capture:
            @asynccontextmanager
            async def realtime(self):
                yield Microphone()

        async def handle(reader, writer):
            try:
                self.assertEqual(load_json_line(await reader.readline()), {"op": "realtime"})
                await serve_realtime(reader, writer, Capture(), speaker)
            finally:
                writer.close()
                await writer.wait_closed()
                disconnected.set()

        async with await asyncio.start_server(handle, "127.0.0.1", 0) as server:
            port = server.sockets[0].getsockname()[1]

            async def open_audio(_path, **kwargs):
                return await asyncio.open_connection("127.0.0.1", port, **kwargs)

            with patch.object(asyncio, "open_unix_connection", open_audio, create=True):
                async with RealtimeAudio("fixture") as audio:
                    accepted = asyncio.Queue()
                    audio.on_speaker_accept = lambda rid, stamp: accepted.put_nowait((rid, stamp))
                    self.assertEqual(await asyncio.wait_for(anext(audio.microphone()), 1), PACKET)
                    audio.begin_response("reply")
                    await audio.play("reply", DOWNLINK * 2)
                    _, pcm = await self.next_call(speaker)
                    self.assertEqual(len(pcm), 2_560)
                    rid, stamp = await asyncio.wait_for(accepted.get(), 1)
                    self.assertEqual(rid, "reply")
                    self.assertGreater(stamp, 0)
                    await audio.cancel_response("reply")
                    self.assertEqual(await self.next_call(speaker), ("stop", None))
                    self.assertEqual(audio.metrics["mic_packets"], 1)
                await asyncio.wait_for(disconnected.wait(), 1)


if __name__ == "__main__":
    unittest.main()
