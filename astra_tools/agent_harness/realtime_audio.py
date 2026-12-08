"""Local duplex audio link between the real-time gateway and the G1 voice service."""

from __future__ import annotations

import asyncio
from array import array
import base64
from contextlib import aclosing, suppress
import sys
import time
from uuid import uuid4

from .g1_voice_capture import AudioUnavailable, REALTIME_FRAME_BYTES
from .g1_voice_protocol import (
    MAX_MESSAGE_BYTES, default_socket_path, dump_json_line, load_json_line, request_service, tool_request,
)


_TIMEOUT_S = 1.0
_LOCAL_MIC_QUEUE = 250  # Five seconds at 20 ms per frame; the first frame is immediately readable.
_MAX_INPUT_CHUNK = 4_800
_PLAYBACK_BYTES_PER_SECOND = 32_000
_PLAYBACK_CHUNK_BYTES = 2_560  # 80 ms, small enough to stop on an interruption.
_MAX_PLAYBACK_BYTES = 12 * _PLAYBACK_BYTES_PER_SECOND
_MAX_QUEUED_RESPONSES = 16
_PLAYBACK_LEAD_S = .020


def _encode(pcm):
    return base64.b64encode(pcm).decode("ascii")


def _decode(encoded):
    if not isinstance(encoded, str):
        raise ValueError("invalid PCM data")
    return base64.b64decode(encoded, validate=True)


class RealtimeAudio:
    """Request one mic stream and submit reply audio without waiting for speaker playback."""

    def __init__(self, socket_path=None):
        self.socket_path = socket_path or default_socket_path()
        self.metrics = {"mic_packets": 0, "mic_underruns": 0, "mic_dropped": 0, "client_mic_dropped": 0}
        self.on_speaker_accept = None
        self._writer = None
        self._receiver = None
        self._pcm = asyncio.Queue(maxsize=_LOCAL_MIC_QUEUE)
        self.mic_packet_received_ns = None
        self._closed = asyncio.Event()
        self._error = None

    async def __aenter__(self):
        self._closed.clear()
        self._error = None
        while not self._pcm.empty():
            self._pcm.get_nowait()
        try:
            async with asyncio.timeout(_TIMEOUT_S):
                reader, self._writer = await asyncio.open_unix_connection(self.socket_path, limit=MAX_MESSAGE_BYTES)
                self._writer.write(dump_json_line({"op": "realtime"}))
                await self._writer.drain()
                result = load_json_line(await reader.readline())
                if result != {"op": "ready"}:
                    raise AudioUnavailable(result.get("error", "voice_service_realtime_unavailable"))
        except (OSError, ValueError, TimeoutError) as exc:
            await self.__aexit__(None, None, None)
            if isinstance(exc, AudioUnavailable):
                raise
            raise AudioUnavailable("voice_service_unavailable") from exc
        except asyncio.CancelledError:
            await self.__aexit__(None, None, None)
            raise
        self._receiver = asyncio.create_task(self._receive(reader))
        return self

    async def __aexit__(self, *unused):
        if self._receiver is not None:
            self._receiver.cancel()
            await asyncio.gather(self._receiver, return_exceptions=True)
            self._receiver = None
        if self._writer is not None:
            self._writer.close()
            with suppress(OSError, TimeoutError):
                await asyncio.wait_for(self._writer.wait_closed(), _TIMEOUT_S)
            self._writer = None

    async def _receive(self, reader):
        try:
            while raw := await reader.readline():
                message = load_json_line(raw)
                if message["op"] == "error":
                    raise AudioUnavailable(message.get("error", "audio_unavailable"))
                if message["op"] == "playback":
                    self.metrics.update(message["metrics"])
                    self.metrics["playback_response_id"] = message.get("response_id")
                    accepted_ns = message["metrics"].get("playback_first_accepted_monotonic_ns")
                    if self.on_speaker_accept and type(accepted_ns) is int:
                        self.on_speaker_accept(self.metrics["playback_response_id"], accepted_ns)
                    continue
                frame = _decode(message["pcm"])
                if message["op"] != "microphone" or len(frame) != REALTIME_FRAME_BYTES:
                    raise ValueError("invalid microphone message")
                self.metrics["mic_packets"] += 1
                self.metrics["mic_underruns"] += int(message.get("underrun", False))
                self.metrics["mic_dropped"] = message.get("dropped", 0)
                if self._pcm.full():
                    self._pcm.get_nowait()
                    self.metrics["client_mic_dropped"] += 1
                self._pcm.put_nowait((time.monotonic_ns(), frame))
            self._error = AudioUnavailable("voice_service_interrupted")
        except (OSError, ValueError, KeyError) as exc:
            self._error = exc if isinstance(exc, AudioUnavailable) else AudioUnavailable("invalid_voice_stream")
        finally:
            self._closed.set()
            # Wake a waiting microphone consumer and discard samples from the closed capture.
            while not self._pcm.empty():
                self._pcm.get_nowait()
            self._pcm.put_nowait(None)

    @property
    def pending_mic_frames(self):
        return self._pcm.qsize()

    async def microphone(self):
        while (packet := await self._pcm.get()) is not None:
            self.mic_packet_received_ns, frame = packet
            yield frame
        raise self._error or AudioUnavailable("voice_service_interrupted")

    def _write(self, message):
        if self._writer is None or self._closed.is_set():
            raise self._error or AudioUnavailable("voice_service_interrupted")
        self._writer.write(dump_json_line(message))

    def begin_response(self, response_id):
        self._write({"op": "begin", "response_id": response_id})

    async def _drain(self):
        try:
            await asyncio.wait_for(self._writer.drain(), _TIMEOUT_S)
        except (OSError, TimeoutError) as exc:
            raise AudioUnavailable("voice_service_interrupted") from exc

    async def play(self, response_id, pcm):
        for offset in range(0, len(pcm), _MAX_INPUT_CHUNK):
            self._write({"op": "play", "response_id": response_id,
                         "pcm": _encode(pcm[offset:offset + _MAX_INPUT_CHUNK])})
            await self._drain()

    async def end_response(self, response_id):
        self._write({"op": "end", "response_id": response_id})
        await self._drain()

    async def cancel_response(self, response_id):
        self._write({"op": "cancel", "response_id": response_id})
        await self._drain()

    async def tool(self, name, arguments):
        try:
            request = tool_request(name, arguments)
        except (ValueError, TypeError) as exc:
            return {"ok": False, "error": "unknown_tool" if str(exc) == "unknown_tool" else "invalid_arguments"}
        return await request_service(self.socket_path, request)


class Downsample24k:
    """Convert continuous S16LE audio to 16 kHz, preserving phase across PCM chunks."""

    def __init__(self):
        self._tail = b""

    def convert(self, pcm):
        block = self._tail + pcm
        end = len(block) // 6 * 6
        self._tail = block[end:]
        source = array("h", block[:end])
        if sys.byteorder != "little":
            source.byteswap()
        result = array("h")
        for first, middle, last in zip(source[0::3], source[1::3], source[2::3]):
            # Average the input samples over each output sample interval.
            result.append((2 * first + middle) // 3)
            result.append((middle + 2 * last) // 3)
        if sys.byteorder != "little":
            result.byteswap()
        return result.tobytes()

    def finish(self):
        tail, self._tail = self._tail, b""
        if len(tail) < 4:
            return b""
        # Two remaining input samples contribute one complete output sample.
        return self.convert(tail[:4] + tail[2:4])[:2]


class _Response:
    def __init__(self):
        self.stream_id = uuid4().hex
        self.resampler = Downsample24k()
        self.pcm = bytearray()
        self.ending = False
        self.first_accepted_ns = None


class RealtimePlayback:
    """Serialize G1 speaker streams, with a bounded queue discarded on barge-in."""

    def __init__(self, speaker, report):
        self.speaker = speaker
        self.report = report
        self.responses = {}
        self.buffered = 0
        self.closing = False
        self.sdk_response_id = None
        self.stop_needed = False
        self.play_until = 0.0
        self.wake = asyncio.Event()
        self.task = None
        self.metrics = {"playback_chunks": 0, "playback_dropped_bytes": 0, "playback_errors": 0}

    def begin(self, response_id):
        if response_id in self.responses or len(self.responses) >= _MAX_QUEUED_RESPONSES:
            return
        if self.responses:
            self.end(next(reversed(self.responses)))
        self.responses[response_id] = _Response()
        self.wake.set()

    def _append(self, response, pcm):
        size = min(len(pcm), _MAX_PLAYBACK_BYTES - self.buffered)
        response.pcm.extend(pcm[:size])
        self.buffered += size
        self.metrics["playback_dropped_bytes"] += len(pcm) - size
        self.wake.set()

    def add(self, response_id, pcm):
        response = self.responses.get(response_id)
        if response is not None and not response.ending:
            self._append(response, response.resampler.convert(pcm))

    def end(self, response_id):
        response = self.responses.get(response_id)
        if response is not None and not response.ending:
            response.ending = True
            self._append(response, response.resampler.finish())

    def cancel(self, response_id):
        response = self.responses.pop(response_id, None)
        if response is None:
            return
        self.buffered -= len(response.pcm)
        self.stop_needed = self.stop_needed or self.sdk_response_id == response_id
        self.wake.set()

    async def __aenter__(self):
        self.task = asyncio.create_task(self._run())
        return self

    async def __aexit__(self, *unused):
        self.closing = True
        for response_id in tuple(self.responses):
            self.cancel(response_id)
        self.wake.set()
        await self.task

    async def _run(self):
        loop = asyncio.get_running_loop()
        while True:
            self.wake.clear()
            if self.stop_needed:
                self.stop_needed = False
                await self.speaker.stop_stream()
                self.sdk_response_id = None
                self.play_until = 0.0
            if self.closing:
                return
            now = loop.time()
            wait_until = None
            response_id, response = next(iter(self.responses.items()), (None, None))
            if response is not None and (len(response.pcm) >= _PLAYBACK_CHUNK_BYTES or
                                         (response.ending and response.pcm)):
                wait_until = self.play_until - _PLAYBACK_LEAD_S
                if now >= wait_until:
                    chunk = bytes(response.pcm[:_PLAYBACK_CHUNK_BYTES])
                    del response.pcm[:len(chunk)]
                    self.buffered -= len(chunk)
                    self.sdk_response_id = response_id
                    result = await self.speaker.stream(response.stream_id, chunk)
                    accepted_ns = None
                    if result.get("ok"):
                        accepted = loop.time()
                        accepted_ns = int(accepted * 1_000_000_000)
                        if response.first_accepted_ns is None:
                            response.first_accepted_ns = accepted_ns
                        self.metrics["playback_chunks"] += 1
                        self.play_until = max(accepted, self.play_until) + len(chunk) / _PLAYBACK_BYTES_PER_SECOND
                    else:
                        self.metrics["playback_errors"] += 1
                        self.cancel(response_id)
                    metrics = dict(self.metrics, playback_first_accepted_monotonic_ns=response.first_accepted_ns,
                                   playback_last_accepted_monotonic_ns=accepted_ns)
                    self.report({"op": "playback", "response_id": response_id, "metrics": metrics})
                    continue
            elif response is not None and response.ending:
                wait_until = self.play_until + _PLAYBACK_LEAD_S
                if now >= wait_until:
                    self.cancel(response_id)
                    continue
            if wait_until is None:
                await self.wake.wait()
            else:
                with suppress(TimeoutError):
                    await asyncio.wait_for(self.wake.wait(), max(0.0, wait_until - now))


async def serve_realtime(reader, writer, capture, speaker):
    """Run one same-user connection. The service retains both physical devices."""
    def write(message):
        if not writer.is_closing():
            writer.write(dump_json_line(message))

    async def receive_commands(playback):
        while raw := await reader.readline():
            message = load_json_line(raw)
            response_id = message.get("response_id")
            if not isinstance(response_id, str) or not 1 <= len(response_id) <= 128:
                raise ValueError("invalid response id")
            op = message.get("op")
            if op == "begin":
                playback.begin(response_id)
            elif op == "play":
                pcm = _decode(message.get("pcm"))
                if len(pcm) > _MAX_INPUT_CHUNK:
                    raise ValueError("audio chunk too large")
                playback.add(response_id, pcm)
            elif op == "end":
                playback.end(response_id)
            elif op == "cancel":
                playback.cancel(response_id)
            else:
                raise ValueError("invalid audio operation")

    async def send_mic(microphone):
        async with aclosing(microphone.frames()) as frames:
            async for pcm, underrun in frames:
                write({"op": "microphone", "pcm": _encode(pcm), "underrun": underrun,
                       "dropped": microphone.dropped_frames})
                await asyncio.wait_for(writer.drain(), _TIMEOUT_S)

    try:
        async with capture.realtime() as microphone, RealtimePlayback(speaker, write) as playback:
            write({"op": "ready"})
            commands = asyncio.create_task(receive_commands(playback))
            capture_task = asyncio.create_task(send_mic(microphone))
            tasks = commands, capture_task
            try:
                done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
                for task in done:
                    task.result()
            finally:
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
    except (ValueError, OSError, TimeoutError) as exc:
        reason = str(exc) if isinstance(exc, AudioUnavailable) else "voice_service_interrupted"
        with suppress(OSError, TimeoutError):
            write({"op": "error", "error": reason})
            await asyncio.wait_for(writer.drain(), _TIMEOUT_S)
