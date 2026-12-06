"""Independently owned, local G1 audio service for MCP clients."""
from __future__ import annotations

import argparse
import asyncio
from contextlib import suppress
import hashlib
import os
from pathlib import Path
import signal
import socket
import sqlite3
import stat
import struct
import sys

from .g1_voice_protocol import (
    DEFAULT_SOCKET_PATH, MAX_MESSAGE_BYTES, dump_json_line, load_json_line, validate_request,
)
from .realtime_audio import serve_realtime


REQUEST_TIMEOUT = 2.0
SPEAKER_TIMEOUT = 5.0
MAX_CLIENTS = 16


def failure(code, **fields):
    return {"ok": False, "status": code, "error": code, **fields}


class NativeSpeaker:
    """Keep a Unitree SDK participant alive; exchange one line per submission."""

    def __init__(self, executable, interface):
        self.command = (os.fspath(executable), interface)
        self.process = None
        self._lock = asyncio.Lock()
        self._streaming = False
        self._stream_idle = asyncio.Event()
        self._stream_idle.set()

    async def _exchange(self, request, timeout=SPEAKER_TIMEOUT):
        if self.process is None or self.process.returncode is not None:
            try:
                self.process = await asyncio.create_subprocess_exec(
                    *self.command, stdin=asyncio.subprocess.PIPE,
                    stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL,
                    limit=MAX_MESSAGE_BYTES,
                )
            except OSError:
                return failure("speaker_unavailable")
        try:
            async with asyncio.timeout(timeout):
                self.process.stdin.write(dump_json_line(request))
                await self.process.stdin.drain()
                result = load_json_line(await self.process.stdout.readline())
            code = result["code"]
            if type(code) is not int:
                raise ValueError("invalid speaker receipt")
        except (OSError, TimeoutError, ValueError, KeyError):
            await self.close()
            return failure("outcome_unknown")
        if code == 0:
            return {"ok": True, "status": "accepted"}
        if "text" in request and code in {100, 3103, 3203, 3204}:
            return failure("tts_rejected", sdk_code=code)
        # A transport failure or timeout does not establish whether audio played.
        return failure("outcome_unknown", sdk_code=code)

    async def speak(self, text):
        try:
            await asyncio.wait_for(self._stream_idle.wait(), timeout=1.0)
        except TimeoutError:
            return failure("speaker_busy")
        async with self._lock:
            if self._streaming:
                return failure("speaker_busy")
            return await self._exchange({"text": text})

    async def stream(self, stream_id, pcm):
        async with self._lock:
            self._streaming = True
            self._stream_idle.clear()
            return await self._exchange({"op": "play", "stream_id": stream_id, "pcm": pcm.hex()}, timeout=1.0)

    async def stop_stream(self):
        async with self._lock:
            try:
                if self._streaming:
                    return await self._exchange({"op": "stop"}, timeout=1.0)
                return {"ok": True, "status": "idle"}
            finally:
                self._streaming = False
                self._stream_idle.set()

    async def close(self):
        process, self.process = self.process, None
        if process is None:
            return
        process.stdin.close()
        if process.returncode is None:
            with suppress(ProcessLookupError):
                process.terminate()
            try:
                await asyncio.wait_for(process.wait(), .5)
            except TimeoutError:
                with suppress(ProcessLookupError):
                    process.kill()
                await process.wait()


class VoiceService:
    def __init__(self, capture, speaker, receipt_path):
        self.capture = capture
        self.speaker = speaker
        self.listening = False
        self.pending_speech = None
        self.db = sqlite3.connect(receipt_path, timeout=.3)
        self.db.execute("PRAGMA synchronous = FULL")
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS speech_requests ("
            "request_id TEXT PRIMARY KEY, signature TEXT NOT NULL, receipt TEXT NOT NULL)"
        )

    async def call(self, request):
        if request["op"] == "listen":
            if self.listening:
                return failure("busy")
            self.listening = True
            try:
                return await self.capture.listen(request["timeout_s"])
            finally:
                self.listening = False
        return await self.speak(request["request_id"], request["text"])

    async def speak(self, request_id, text):
        signature = hashlib.sha256(text.encode("utf-8")).hexdigest()
        pending = self.pending_speech
        if pending is not None and pending[0] == request_id:
            if pending[1] != signature:
                return failure("request_id_conflict", request_id=request_id)
            return await asyncio.shield(pending[2])
        uncertain = failure("outcome_unknown", request_id=request_id)
        # Reserve durably before sending a physical request. A crash between
        # reservation and the final receipt cannot cause a repeated submission.
        with self.db:
            receipt = self.db.execute(
                "SELECT signature, receipt FROM speech_requests WHERE request_id = ?", (request_id,)
            ).fetchone()
            if receipt is not None:
                if receipt[0] != signature:
                    return failure("request_id_conflict", request_id=request_id)
                return load_json_line(receipt[1].encode("utf-8"))
            if pending is not None:
                return failure("busy", request_id=request_id)
            reserved = self.db.execute(
                "INSERT OR IGNORE INTO speech_requests VALUES (?, ?, ?)",
                (request_id, signature, dump_json_line(uncertain).decode("utf-8")),
            )
            if reserved.rowcount == 0:
                # Another owner sharing this receipt database reserved the ID.
                return uncertain
        task = asyncio.create_task(self._speak(request_id, text, uncertain))
        self.pending_speech = (request_id, signature, task)
        # A disconnected MCP client can't revoke a request already sent to DDS.
        return await asyncio.shield(task)

    async def _speak(self, request_id, text, uncertain):
        try:
            try:
                result = dict(await self.speaker.speak(text), request_id=request_id)
                with self.db:
                    self.db.execute(
                        "UPDATE speech_requests SET receipt = ? WHERE request_id = ?",
                        (dump_json_line(result).decode("utf-8"), request_id),
                    )
                return result
            except (OSError, RuntimeError, ValueError, sqlite3.Error):
                return uncertain
        finally:
            self.pending_speech = None

    async def close(self):
        try:
            if self.pending_speech is not None:
                await self.pending_speech[2]
            await self.speaker.close()
        finally:
            self.db.close()
            await self.capture.close()


def _private_directory(path):
    path.mkdir(mode=0o700, parents=True, exist_ok=True)
    info = path.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.getuid() or info.st_mode & 0o077:
        raise PermissionError(f"voice directory must be owned by this user and private: {path}")


def _clear_stale_socket(path):
    try:
        info = path.lstat()
    except FileNotFoundError:
        return
    if not stat.S_ISSOCK(info.st_mode) or info.st_uid != os.getuid():
        raise PermissionError(f"refusing to replace a file or another user's socket: {path}")
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
        probe.settimeout(.25)
        try:
            probe.connect(os.fspath(path))
        except ConnectionRefusedError:
            path.unlink()
            return
    raise OSError(f"voice service socket is already active: {path}")


def _same_user(writer):
    connection = writer.get_extra_info("socket")
    ucred = connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize("3i"))
    return struct.unpack("3i", ucred)[1] == os.getuid()


async def _reply(reader, request, service):
    work = asyncio.create_task(service.call(request))
    disconnect = asyncio.create_task(reader.read(1))
    try:
        await asyncio.wait((work, disconnect), return_when=asyncio.FIRST_COMPLETED)
        return work.result() if work.done() else None
    finally:
        work.cancel()
        disconnect.cancel()
        await asyncio.gather(work, disconnect, return_exceptions=True)


async def serve(path, state_dir, capture, speaker, stop):
    """Run until stop is set. All recordings belong to a live request."""
    import fcntl

    path, state_dir = Path(path), Path(state_dir)
    _private_directory(path.parent)
    _private_directory(state_dir)
    lock_fd = os.open(path.with_name(path.name + ".lock"),
                      os.O_CREAT | os.O_NOFOLLOW | os.O_WRONLY, 0o600)
    service = None
    server = None
    created_socket = None
    clients = set()

    async def handle(reader, writer):
        if len(clients) >= MAX_CLIENTS:
            writer.close()
            return
        client = asyncio.current_task()
        clients.add(client)
        try:
            if not _same_user(writer):
                return
            try:
                raw = await asyncio.wait_for(reader.readline(), REQUEST_TIMEOUT)
                if not raw:
                    return
                request = load_json_line(raw)
                if request == {"op": "realtime"}:
                    await serve_realtime(reader, writer, capture, speaker)
                    return
                request = validate_request(request)
            except (ValueError, TimeoutError, RecursionError):
                result = failure("invalid_request")
            else:
                try:
                    result = await _reply(reader, request, service)
                except (OSError, RuntimeError, ValueError, sqlite3.Error):
                    result = failure("service_unavailable")
            if result is not None:
                writer.write(dump_json_line(result))
                await asyncio.wait_for(writer.drain(), REQUEST_TIMEOUT)
        except OSError:
            pass
        finally:
            clients.discard(client)
            writer.close()
            with suppress(ConnectionError):
                await writer.wait_closed()

    try:
        try:
            fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise OSError(f"voice service already owns {path}") from None
        _clear_stale_socket(path)
        service = VoiceService(capture, speaker, state_dir / "receipts.sqlite3")
        server = await asyncio.start_unix_server(handle, path, limit=MAX_MESSAGE_BYTES,
                                                 start_serving=False)
        created_socket = path.lstat()
        path.chmod(0o600)
        await server.start_serving()
        await stop.wait()
    finally:
        try:
            if server is not None:
                server.close()
            outstanding = tuple(clients)
            for client in outstanding:
                client.cancel()
            await asyncio.gather(*outstanding, return_exceptions=True)
            if server is not None:
                await server.wait_closed()
            if service is not None:
                await service.close()
        finally:
            if created_socket is not None:
                with suppress(FileNotFoundError):
                    if os.path.samestat(path.lstat(), created_socket):
                        path.unlink()
            os.close(lock_fd)


def main():
    from .g1_voice_capture import Capture

    default_state = Path(os.environ.get("XDG_STATE_HOME") or Path.home() / ".local/state")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", type=Path, default=Path(DEFAULT_SOCKET_PATH))
    parser.add_argument("--state-dir", type=Path, default=default_state / "astra-navigation/g1-voice")
    parser.add_argument("--model-dir", type=Path, required=True)
    parser.add_argument("--speaker-helper", type=Path, required=True)
    parser.add_argument("--interface", default="eth0")
    parser.add_argument("--usb-device", help="ALSA PCM device such as plughw:CARD=USB,DEV=0")
    args = parser.parse_args()

    async def run():
        stop = asyncio.Event()
        loop = asyncio.get_running_loop()
        for sig in (signal.SIGINT, signal.SIGTERM):
            loop.add_signal_handler(sig, stop.set)
        capture = Capture(args.model_dir, interface=args.interface, usb_device=args.usb_device)
        speaker = NativeSpeaker(args.speaker_helper, args.interface)
        await serve(args.socket.expanduser(), args.state_dir.expanduser(), capture, speaker, stop)

    try:
        asyncio.run(run())
    except (OSError, sqlite3.Error) as exc:
        print(f"G1 voice service: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
