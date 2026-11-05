"""Decoder for pihai's shared RealSense depth ZMQ stream."""
from __future__ import annotations

import json
import math
from typing import Any, Dict, Sequence

import numpy as np


DEPTH_PROTOCOL_VERSION = 1


class StaleDepthCaptureError(ValueError):
    """A valid packet is too old; its subscriber connection may be backlogged."""


def _integer(header: Dict[str, Any], key: str) -> int:
    value = header.get(key)
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError("depth %s must be an integer" % key)
    return value


def decode_depth_packet(parts: Sequence[bytes]) -> tuple[Dict[str, Any], np.ndarray]:
    """Decode a version-1 ``[JSON header, uint16 depth bytes]`` packet.

    The publisher is ``hiking_deploy_g1/instinct_onboard/scripts/
    stream_depth_history.py``. It publishes RealSense global timestamps as
    Unix nanoseconds and includes the depth scale and pinhole intrinsics.
    """
    if len(parts) != 2:
        raise ValueError("expected a two-part metadata/depth packet")
    try:
        header = json.loads(parts[0].decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ValueError("invalid depth metadata JSON") from error
    if not isinstance(header, dict):
        raise ValueError("depth metadata must be a JSON object")
    if _integer(header, "version") != DEPTH_PROTOCOL_VERSION:
        raise ValueError("unsupported depth protocol version")
    if header.get("dtype") != "uint16":
        raise ValueError("depth payload dtype must be uint16")
    if header.get("clock") != "unix_time":
        raise ValueError("depth capture timestamp must use the unix_time clock")

    try:
        width, height = _integer(header, "width"), _integer(header, "height")
        frame_id, capture_time_ns = _integer(header, "frame_id"), _integer(header, "capture_time_ns")
        depth_scale = float(header["depth_scale"])
        intrinsics = {key: float(header[key]) for key in ("fx", "fy", "ppx", "ppy")}
    except (KeyError, TypeError, ValueError, OverflowError) as error:
        raise ValueError("depth metadata is missing valid dimensions, timestamp, scale, or intrinsics") from error
    if width <= 0 or height <= 0:
        raise ValueError("depth image dimensions must be positive")
    if frame_id < 0 or capture_time_ns <= 0:
        raise ValueError("depth frame id and capture timestamp must be nonnegative/nonzero")
    if capture_time_ns // 1_000_000_000 > 2_147_483_647:
        raise ValueError("depth capture timestamp exceeds ROS Time range")
    if not math.isfinite(depth_scale) or depth_scale <= 0:
        raise ValueError("depth scale must be finite and positive")
    if not math.isfinite(intrinsics["fx"]) or intrinsics["fx"] <= 0:
        raise ValueError("depth fx must be finite and positive")
    if not math.isfinite(intrinsics["fy"]) or intrinsics["fy"] <= 0:
        raise ValueError("depth fy must be finite and positive")
    if not all(math.isfinite(intrinsics[key]) for key in ("ppx", "ppy")):
        raise ValueError("depth principal point must be finite")

    payload = parts[1]
    expected_bytes = width * height * np.dtype(np.uint16).itemsize
    if len(payload) != expected_bytes:
        raise ValueError("depth payload length is %d bytes; expected %d" % (len(payload), expected_bytes))
    image = np.frombuffer(payload, dtype="<u2").reshape(height, width)
    return header, image


def validate_depth_capture(metadata: Dict[str, Any], *, now_ns: int,
                           max_age_sec: float, future_tolerance_sec: float,
                           last_capture_time_ns=None, last_frame_id=None) -> None:
    """Reject stale/replayed captures without using arrival time as capture time.

    A publisher restart resets its frame counter. Allow a lower counter when
    its capture timestamp is strictly newer and fresh. Equal frame counters
    or timestamps never refresh health.
    """
    stamp = metadata["capture_time_ns"]
    age_ns = now_ns - stamp
    if age_ns > max_age_sec * 1_000_000_000:
        raise StaleDepthCaptureError("shared depth capture is too old")
    if age_ns < -future_tolerance_sec * 1_000_000_000:
        raise ValueError("shared depth capture timestamp is in the future")
    if last_capture_time_ns is not None and stamp <= last_capture_time_ns:
        raise ValueError("shared depth capture timestamp did not advance")
    frame_id = metadata["frame_id"]
    if last_frame_id is not None:
        if frame_id == last_frame_id:
            raise ValueError("shared depth frame id repeated")
