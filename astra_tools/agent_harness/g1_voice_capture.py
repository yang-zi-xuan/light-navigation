"""Capture one spoken utterance and transcribe it on the robot."""

from __future__ import annotations

import asyncio
from array import array
from concurrent.futures import ThreadPoolExecutor
from contextlib import asynccontextmanager, suppress
from pathlib import Path
import socket
import struct
import sys


SAMPLE_RATE = 16_000
PCM_BLOCK_BYTES = 5_120
REALTIME_FRAME_S = .020
REALTIME_FRAME_BYTES = 640
REALTIME_BUFFER_BYTES = 2 * PCM_BLOCK_BYTES
G1_GROUP = "239.168.123.161"
G1_PORT = 5555
G1_SIGNAL_TIMEOUT_S = 1.5

_MODEL_FILES = {
    "encoder": "encoder-epoch-99-avg-1.int8.onnx",
    "decoder": "decoder-epoch-99-avg-1.onnx",
    "joiner": "joiner-epoch-99-avg-1.int8.onnx",
    "tokens": "tokens.txt",
}


class AudioUnavailable(OSError):
    """The audio source could not supply a usable stream."""


@asynccontextmanager
async def g1_pcm(interface: str):
    """Yield the next datagram from the G1 microphone's selected interface."""
    import fcntl

    loop = asyncio.get_running_loop()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        nic = struct.pack("256s", interface.encode())
        interface_addr = fcntl.ioctl(sock.fileno(), 0x8915, nic)[20:24]  # SIOCGIFADDR
        sock.bind((G1_GROUP, G1_PORT))
        # On Linux, deliver only on this socket's own multicast membership.
        sock.setsockopt(socket.IPPROTO_IP, getattr(socket, "IP_MULTICAST_ALL", 49), 0)
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                        socket.inet_aton(G1_GROUP) + interface_addr)
        sock.setblocking(False)

        async def receive():
            return await loop.sock_recv(sock, 65_535)

        yield receive


@asynccontextmanager
async def usb_pcm(device: str, *, block_bytes=PCM_BLOCK_BYTES):
    """Yield raw PCM from the configured ALSA capture device."""
    timing = ("--period-time=20000", "--buffer-time=80000") if block_bytes == REALTIME_FRAME_BYTES else ()
    process = await asyncio.create_subprocess_exec(
        "arecord", "-q", "-D", device, "-t", "raw", "-f", "S16_LE",
        "-r", str(SAMPLE_RATE), "-c", "1", *timing,
        stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL,
    )

    async def receive():
        try:
            return await process.stdout.readexactly(block_bytes)
        except asyncio.IncompleteReadError as exc:
            raise AudioUnavailable from exc

    try:
        yield receive
    finally:
        if process.returncode is None:
            with suppress(ProcessLookupError):
                process.terminate()
        try:
            await asyncio.wait_for(process.communicate(), timeout=.5)
        except TimeoutError:
            with suppress(ProcessLookupError):
                process.kill()
            await process.communicate()


async def _next_block(receive):
    while True:
        frame = await receive()
        if 4 <= len(frame) <= 32_768 and len(frame) % 2 == 0:
            return frame


async def _next_pcm(receive):
    samples = array("h", await _next_block(receive))
    if sys.byteorder != "little":
        samples.byteswap()
    return samples


def _failure(error: str):
    return {"ok": False, "status": error, "error": error}


class LiveMicrophone:
    """Fan out one physical microphone at the cadence of the remote API."""

    def __init__(self, interface, usb_device):
        self.interface = interface
        self.usb_device = usb_device
        self.source = None
        self.buffer = bytearray()
        self.ready = asyncio.Event()
        self.sink = None
        self.dropped_frames = 0

    def _append(self, block):
        self.buffer.extend(block)
        overflow = len(self.buffer) - REALTIME_BUFFER_BYTES
        if overflow > 0:
            frames = (overflow + REALTIME_FRAME_BYTES - 1) // REALTIME_FRAME_BYTES
            del self.buffer[:frames * REALTIME_FRAME_BYTES]
            self.dropped_frames += frames
        self.ready.set()

    async def _capture(self, audio, source):
        async with audio as receive:
            async with asyncio.timeout(G1_SIGNAL_TIMEOUT_S):
                block = await _next_block(receive)
                while source == "g1_mic" and block == block[:2] * (len(block) // 2):
                    block = await _next_block(receive)
            if self.source is not None:
                self.buffer.clear()
            self.source = source
            self._append(block)
            while True:
                self._append(await asyncio.wait_for(_next_block(receive), G1_SIGNAL_TIMEOUT_S))

    async def _run(self):
        try:
            await self._capture(g1_pcm(self.interface), "g1_mic")
        except (OSError, TimeoutError):
            if self.usb_device:
                try:
                    await self._capture(usb_pcm(self.usb_device, block_bytes=REALTIME_FRAME_BYTES), "usb_mic")
                except (OSError, TimeoutError) as exc:
                    raise AudioUnavailable("audio_unavailable") from exc
            else:
                raise AudioUnavailable("audio_unavailable") from None
        finally:
            self.ready.set()

    @asynccontextmanager
    async def subscribe(self):
        queue = asyncio.Queue(maxsize=16)
        self.sink = queue

        async def receive():
            frame = await queue.get()
            if frame is None:
                raise AudioUnavailable("audio_unavailable")
            return frame

        try:
            yield receive
        finally:
            self.sink = None

    def _share(self, frame):
        queue = self.sink
        if queue is not None:
            if queue.full():
                queue.get_nowait()
            queue.put_nowait(frame)

    async def frames(self):
        producer = asyncio.create_task(self._run())
        loop = asyncio.get_running_loop()
        try:
            await self.ready.wait()
            deadline = loop.time()
            while True:
                if producer.done():
                    producer.result()
                await asyncio.sleep(max(0.0, deadline - loop.time()))
                missing = len(self.buffer) < REALTIME_FRAME_BYTES
                frame = bytes(REALTIME_FRAME_BYTES) if missing else bytes(self.buffer[:REALTIME_FRAME_BYTES])
                if not missing:
                    del self.buffer[:REALTIME_FRAME_BYTES]
                self._share(frame)
                yield frame, missing
                # Never burst old microphone packets after an event-loop stall.
                now = loop.time()
                deadline = deadline + REALTIME_FRAME_S
                if now - deadline >= REALTIME_FRAME_S:
                    deadline = now + REALTIME_FRAME_S
        finally:
            self._share(None)
            producer.cancel()
            await asyncio.gather(producer, return_exceptions=True)


class Capture:
    """A warm recognizer with at most one open microphone session."""

    def __init__(self, model_dir: str | Path, interface: str = "eth0",
                 usb_device: str | None = None):
        self.model_dir = Path(model_dir)
        self.interface = interface
        self.usb_device = usb_device
        self._worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="g1-asr")
        self._loading = None
        self._recognizer = None
        self._listening = False
        self._live = None
        self._closed = False

    def _load_recognizer(self):
        assets = {key: self.model_dir / filename for key, filename in _MODEL_FILES.items()}
        if not all(path.is_file() for path in assets.values()):
            return False
        try:
            import sherpa_onnx

            self._recognizer = sherpa_onnx.OnlineRecognizer.from_transducer(
                **{key: str(path) for key, path in assets.items()},
                sample_rate=SAMPLE_RATE, num_threads=1, provider="cpu",
                decoding_method="greedy_search", enable_endpoint_detection=True,
                rule2_min_trailing_silence=.7, rule3_min_utterance_length=31.0,
            )
        except (ImportError, OSError, RuntimeError, ValueError):
            return False
        return True

    async def start(self):
        if self._closed:
            return False
        if self._loading is None:
            self._loading = asyncio.get_running_loop().run_in_executor(
                self._worker, self._load_recognizer)
        return await asyncio.shield(self._loading)

    async def close(self):
        if not self._closed:
            self._closed = True
            await asyncio.to_thread(self._worker.shutdown, wait=True, cancel_futures=True)
            self._recognizer = None

    def _feed(self, stream, samples):
        recognizer = self._recognizer
        stream.accept_waveform(SAMPLE_RATE, [sample / 32768.0 for sample in samples])
        while recognizer.is_ready(stream):
            recognizer.decode_stream(stream)
        if not recognizer.is_endpoint(stream):
            return ""
        text = recognizer.get_result(stream).strip()
        if not text:
            recognizer.reset(stream)
        return text

    async def _listen_source(self, audio, deadline, *, require_signal):
        loop = asyncio.get_running_loop()
        async with audio as receive:
            first_frame_deadline = deadline
            if require_signal:
                first_frame_deadline = min(deadline, loop.time() + G1_SIGNAL_TIMEOUT_S)
            try:
                async with asyncio.timeout_at(first_frame_deadline):
                    samples = await _next_pcm(receive)
                    # Some firmware emits constant frames even without a usable microphone signal.
                    while require_signal and min(samples) == max(samples):
                        samples = await _next_pcm(receive)
            except TimeoutError as exc:
                raise AudioUnavailable from exc

            async with asyncio.timeout_at(deadline):
                stream = await loop.run_in_executor(self._worker, self._recognizer.create_stream)
                while True:
                    text = await loop.run_in_executor(self._worker, self._feed, stream, samples)
                    if text:
                        return text
                    samples = await _next_pcm(receive)

    @asynccontextmanager
    async def realtime(self):
        if self._live is not None or self._listening:
            raise AudioUnavailable("busy")
        self._live = LiveMicrophone(self.interface, self.usb_device)
        try:
            yield self._live
        finally:
            self._live = None

    async def listen(self, timeout_s: float):
        if self._listening:
            return _failure("busy")
        self._listening = True
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout_s
        try:
            try:
                async with asyncio.timeout_at(deadline):
                    if not await self.start():
                        return _failure("asr_unavailable")
            except TimeoutError:
                return _failure("asr_unavailable")
            live = self._live
            if live is not None:
                text = await self._listen_source(live.subscribe(), deadline, require_signal=False)
                return {"ok": True, "status": "heard", "text": text, "source": live.source}
            try:
                source = "g1_mic"
                text = await self._listen_source(g1_pcm(self.interface), deadline, require_signal=True)
            except TimeoutError:
                return _failure("timeout")
            except OSError:
                if not self.usb_device or loop.time() >= deadline:
                    return _failure("audio_unavailable")
                source = "usb_mic"
                text = await self._listen_source(usb_pcm(self.usb_device), deadline, require_signal=False)
            return {"ok": True, "status": "heard", "text": text, "source": source}
        except TimeoutError:
            return _failure("timeout")
        except OSError:
            return _failure("audio_unavailable")
        except (RuntimeError, ValueError):
            return _failure("asr_unavailable")
        finally:
            self._listening = False
