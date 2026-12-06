"""Read existing ROS camera JPEGs in the realtime video CPU group."""

from __future__ import annotations

import asyncio
import base64
from contextlib import suppress
from dataclasses import dataclass
import hashlib
import json
import os
import sys

from .codex_runtime import RobotRuntime
from .config import RGB_CAMERA_OPERATIONS


MAX_JPEG_BYTES = 2_000_000
_PIPE_LIMIT = ((MAX_JPEG_BYTES + 2) // 3) * 4 + 4096


@dataclass(frozen=True)
class VideoFrame:
    source: str
    stamp_ns: int
    capture_stamp_ns: int
    jpeg_base64: str
    sha256: str
    view_pose: dict | None = None
    projection: str | None = None
    bearing_frame: str | None = None


async def _sample(runtime, source):
    metadata, images = await runtime.observation(source, media=True)
    if not images or images[0].get("mime_type") != "image/jpeg":
        return None
    stamp_ns = metadata.get("stamp_ns")
    capture_stamp_ns = metadata.get("capture_stamp_ns") or stamp_ns
    encoded = images[0]["data"]
    if type(stamp_ns) is not int or stamp_ns <= 0 or type(capture_stamp_ns) is not int:
        return None
    if capture_stamp_ns <= 0 or not isinstance(encoded, str) or len(encoded) >= _PIPE_LIMIT:
        return None
    try:
        jpeg = base64.b64decode(encoded, validate=True)
    except ValueError:
        return None
    if len(jpeg) > MAX_JPEG_BYTES or not jpeg.startswith(b"\xff\xd8"):
        return None
    return {"source": source, "stamp_ns": stamp_ns, "capture_stamp_ns": capture_stamp_ns,
            "jpeg_base64": encoded, "sha256": hashlib.sha256(jpeg).hexdigest(),
            "view_pose": metadata.get("view_pose"), "projection": metadata.get("projection"),
            "bearing_frame": metadata.get("bearing_frame")}


async def _worker():
    runtime = RobotRuntime(journal_enabled=False)
    while line := await asyncio.to_thread(sys.stdin.readline):
        source = line.strip()
        sample = await _sample(runtime, source) if source in RGB_CAMERA_OPERATIONS else None
        print(json.dumps(sample, separators=(",", ":")), flush=True)


class VideoWorker:
    def __init__(self):
        self.process = None
        self.lock = asyncio.Lock()

    async def start(self):
        command = [sys.executable, "-m", "agent_harness.realtime_video"]
        enroll = os.environ.get("ASTRA_CPU_ENROLL")
        if enroll:
            command = ["/bin/bash", "-c",
                       'set -e; source "$1"; astra_cpu_enroll realtime-video; shift; exec "$@"',
                       "astra", enroll, *command]
        self.process = await asyncio.create_subprocess_exec(
            *command, stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, limit=_PIPE_LIMIT,
            start_new_session=(os.name == "posix"),
        )
        return self

    async def read(self, source):
        if source not in RGB_CAMERA_OPERATIONS:
            return None
        async with self.lock:
            self.process.stdin.write((source + "\n").encode("ascii"))
            await self.process.stdin.drain()
            line = await self.process.stdout.readline()
            if not line:
                raise OSError("realtime_video_worker_closed")
            result = json.loads(line)
            return VideoFrame(**result) if result else None

    async def close(self):
        if self.process is None:
            return
        self.process.stdin.close()
        try:
            await asyncio.wait_for(self.process.wait(), timeout=2)
        except asyncio.TimeoutError:
            with suppress(ProcessLookupError):
                self.process.kill()
            await self.process.wait()


if __name__ == "__main__":
    with suppress(KeyboardInterrupt):
        asyncio.run(_worker())
