"""Codex depth observation without model settings, MCP or device lifecycle code."""
from __future__ import annotations

import asyncio
import base64
import io
import os

import numpy as np

from .d435 import D435Subscriber


def format_depth(frame, error=None):
    """Keep legacy decoding, but distinguish receive age from source freshness."""
    metadata = {"ok": False, "source": "depth", "sensor": "d435", "freshness_limit_ms": 500.0}
    if frame is None:
        return {**metadata, "fresh": False, "error": error or "No depth frame received"}, []
    metadata.update({key: value for key, value in frame.items() if key != "depth_grid_m"})
    if float(frame.get("age_ms", float("inf"))) > 500.0:
        return {**metadata, "fresh": False, "error": "depth frame is stale"}, []
    if frame.get("source_fresh") is False:
        return {**metadata, "fresh": False, "error": "depth source timestamp is stale, invalid or in the future"}, []

    grid = np.asarray(frame["depth_grid_m"], dtype=np.float32).reshape(frame["grid_height"], frame["grid_width"])
    valid = np.isfinite(grid) & (grid > 0)
    if not valid.any():
        return {**metadata, "fresh": False, "error": "depth frame has no valid pixels"}, []
    from PIL import Image

    distances = np.where(valid, np.clip(grid, 0, 5.0), 5.0)
    pixels = np.where(valid, 1 + np.rint(254 * (1 - distances / 5.0)), 0).astype(np.uint8)
    encoded = io.BytesIO()
    Image.fromarray(pixels).convert("RGB").save(encoded, format="PNG")
    source_verified = frame.get("source_fresh") is True
    metadata.update(ok=True, fresh=True if source_verified else None,
                    source_freshness_unknown=not source_verified,
                    freshness_basis="receive_and_source" if source_verified else "receive_only",
                    depth_unit="m", preview_range_m=5.0,
                    preview_encoding="near=255, far>=5m=1, invalid=0")
    if not source_verified:
        metadata["warning"] = "Source capture age is unverified; only local receive age is known"
    return metadata, [{"data": base64.b64encode(encoded.getvalue()).decode("ascii"),
                       "mime_type": "image/png", "source": "depth"}]


class CodexDepthReader:
    def __init__(self):
        self.subscriber = D435Subscriber(
            os.getenv("D435_ZMQ_ADDR", "tcp://127.0.0.1:5556"),
            int(os.getenv("D435_FRAME_WIDTH", "640")),
            int(os.getenv("D435_FRAME_HEIGHT", "480")),
        )
        self.first_read = True

    async def read(self):
        if self.first_read:
            self.first_read = False
            # A one-call CLI must allow PUB/SUB discovery and the first packet.
            # This never starts a camera and does not block other async tools.
            await asyncio.to_thread(self.subscriber.wait_ready, 0.6)
        return format_depth(self.subscriber.latest(), self.subscriber.error)

    def close(self):
        self.subscriber.close()
