"""ROS-first phone context, with a bounded, read-only ADB-script fallback.

No ROS node, Android Activity, GPS request, wake command or motor publisher is
started here. The trusted sibling reader is always invoked without arguments.
"""
from __future__ import annotations

import asyncio
import copy
import json
import os
from pathlib import Path
import signal
import sys
import time
from types import SimpleNamespace

from . import coarse_location
from .phone_navigation import navigation_observation, navigation_record_from_message


MAX_OUTPUT_BYTES = 256 * 1024
MAX_STDERR_BYTES = 16 * 1024
PROCESS_TIMEOUT_SECONDS = 10.0
CACHE_SECONDS = 0.5


class ReaderFailure(Exception):
    def __init__(self, code):
        self.code = code
        super().__init__(code)


def ipc_socket_missing(endpoint):
    if not isinstance(endpoint, str) or not endpoint.startswith("ipc://"):
        return False
    raw = endpoint[len("ipc://"):]
    # Abstract/non-filesystem IPC addresses cannot be checked with stat.
    if not raw or raw.startswith("@"):
        return False
    path = Path(raw)
    if not path.is_absolute():
        return False
    try:
        return not path.exists()
    except OSError:
        return False


def _has_stream(value):
    return isinstance(value, dict) and (value.get("available") is True or
        "available" not in value and value.get("schema_version") == 1 and value.get("source") == "amap_web_walking")


class PhoneContextReader:
    def __init__(self):
        self._lock = asyncio.Lock()
        self._cache_key = None
        self._cache_record = None
        self._cache_error = None
        self._cache_finished = float("-inf")

    async def invalidate(self):
        """A phone target write must not leave an older cached target visible."""
        async with self._lock:
            self._cache_key = None
            self._cache_record = None
            self._cache_error = None
            self._cache_finished = float("-inf")

    @staticmethod
    def _reader_path(settings):
        configured = getattr(settings, "phone_context_reader", "")
        return (Path(configured).expanduser().resolve() if configured else
                Path(__file__).resolve().parents[2] / "zixuan.yang-dev" / "phone_gps" / "read_navigation.py")

    @staticmethod
    def _decode(text, topic):
        try:
            # Require exactly one bounded JSON object; never recover the last
            # line of stdout after unexpected logs or protocol contamination.
            if not isinstance(text, str) or len(text.encode("utf-8")) > MAX_OUTPUT_BYTES:
                raise ValueError("invalid output size")
            payload = json.loads(text)
            if not isinstance(payload, dict):
                raise ValueError("object required")
            return navigation_record_from_message(SimpleNamespace(data=text), topic)
        except (ValueError, TypeError, OverflowError):
            raise ReaderFailure("invalid_json") from None

    @staticmethod
    async def _execute(python, reader):
        options = {"stdout": asyncio.subprocess.PIPE, "stderr": asyncio.subprocess.PIPE,
                   "stdin": asyncio.subprocess.DEVNULL, "limit": MAX_OUTPUT_BYTES + 1}
        if os.name == "posix":
            options["start_new_session"] = True
        elif os.name == "nt":
            import subprocess
            options["creationflags"] = subprocess.CREATE_NO_WINDOW
        try:
            # No shell, setup script, action/watch/config flags, or credentials.
            process = await asyncio.create_subprocess_exec(python, str(reader), **options)
        except (OSError, ValueError):
            raise ReaderFailure("reader_unavailable") from None

        async def stream(source, maximum, retain):
            chunks, total = [], 0
            while True:
                chunk = await source.read(8192)
                if not chunk:
                    return b"".join(chunks)
                total += len(chunk)
                if total > maximum:
                    raise ReaderFailure("output_too_large")
                if retain:
                    chunks.append(chunk)

        async def terminate():
            if os.name == "posix":
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except (ProcessLookupError, PermissionError):
                    pass
            elif process.returncode is None:
                try:
                    process.kill()
                except ProcessLookupError:
                    pass
            try:
                await asyncio.wait_for(process.wait(), timeout=1.0)
            except (asyncio.TimeoutError, ProcessLookupError):
                pass

        tasks = [asyncio.create_task(stream(process.stdout, MAX_OUTPUT_BYTES, True)),
                 asyncio.create_task(stream(process.stderr, MAX_STDERR_BYTES, False)),
                 asyncio.create_task(process.wait())]
        try:
            stdout, _, returncode = await asyncio.wait_for(asyncio.gather(*tasks), PROCESS_TIMEOUT_SECONDS)
            if returncode != 0:
                raise ReaderFailure("reader_failed")
            try:
                return stdout.decode("utf-8", errors="strict")
            except UnicodeDecodeError:
                raise ReaderFailure("invalid_json") from None
        except BaseException as error:
            for task in tasks:
                task.cancel()
            await terminate()
            await asyncio.gather(*tasks, return_exceptions=True)
            if isinstance(error, asyncio.CancelledError):
                raise
            if isinstance(error, asyncio.TimeoutError):
                raise ReaderFailure("reader_timeout") from None
            if isinstance(error, ReaderFailure):
                raise
            raise ReaderFailure("reader_failed") from None

    async def read(self, bridge_request, endpoint, settings):
        topic = settings.phone_navigation_topic
        freshness = settings.phone_navigation_freshness_ms
        if ipc_socket_missing(endpoint):
            reason = "bridge_missing"
        else:
            try:
                frame = await asyncio.to_thread(bridge_request, "phone_navigation")
            except Exception:
                frame = None
            if _has_stream(frame):
                try:
                    record = self._decode(json.dumps(frame, allow_nan=False), topic)
                    result = navigation_observation(record, topic, freshness)
                except (ValueError, TypeError, ReaderFailure):
                    result = navigation_observation(None, topic, freshness)
                    result["error"] = "Invalid phone context from ROS"
                result.update(transport_source="ros", fallback_reason=None)
                return result
            reason = "phone_stream_missing" if isinstance(frame, dict) and frame.get("available") is False else "bridge_unavailable"
        if not getattr(settings, "phone_context_fallback", True):
            result = navigation_observation(None, topic, freshness)
            result.update(transport_source="ros", fallback_reason=reason, fallback_status="disabled")
            return result

        try:
            reader = self._reader_path(settings)
        except (OSError, ValueError, RuntimeError):
            result = navigation_observation(None, topic, freshness)
            result.update(transport_source="adb_readonly", fallback_reason=reason, fallback_status="reader_unavailable")
            return result
        python = getattr(settings, "phone_context_python", "") or sys.executable
        key = (str(reader), python, topic, freshness)
        async with self._lock:
            if self._cache_key != key or time.monotonic() - self._cache_finished >= CACHE_SECONDS:
                self._cache_record = None
                self._cache_error = None
                if not reader.is_file():
                    self._cache_error = "reader_missing"
                else:
                    try:
                        text = await self._execute(python, reader)
                        self._cache_record = self._decode(text, topic)
                    except ReaderFailure as error:
                        self._cache_error = error.code
                self._cache_key = key
                self._cache_finished = time.monotonic()
            result = navigation_observation(copy.deepcopy(self._cache_record), topic, freshness)
            result.update(transport_source="adb_readonly", fallback_reason=reason,
                          fallback_status=self._cache_error or "read")
            if self._cache_error:
                result["error"] = "Phone context reader unavailable: " + self._cache_error
                result["coarse_location"] = coarse_location.failure_snapshot("unavailable")
            elif result.get("status") in {"disconnected", "unavailable", "missing_state"}:
                result["available"] = False
            return result
