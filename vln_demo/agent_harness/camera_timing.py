"""Bind host-received video frames to a separately measured exposure-time interval."""
import json
import math
import os
from pathlib import Path


DEFAULT_CALIBRATION = Path(__file__).resolve().parents[2] / ".runtime" / "button_camera_calibration.json"


def read_document():
    path = Path(os.getenv("LONGAN_POINT_CALIBRATION") or DEFAULT_CALIBRATION)
    return json.loads(path.read_text(encoding="utf-8"))


def timing_bounds(profile):
    lo, hi = profile["delay_range_ms"]
    samples = profile["measured_delays_ms"]
    if (not isinstance(profile.get("id"), str) or not profile["id"]
            or not isinstance(profile.get("frame_id"), str) or not profile["frame_id"]
            or len(profile["jpeg_size"]) != 2 or any(type(n) is not int or n <= 0 for n in profile["jpeg_size"])
            or not all(type(n) in (int, float) and math.isfinite(n) for n in (lo, hi))
            or not 0 <= lo < hi <= 5000 or not isinstance(samples, list) or len(samples) < 3
            or any(type(n) not in (int, float) or not math.isfinite(n) or not lo <= n <= hi for n in samples)):
        raise ValueError("timing profile requires a validated host-to-exposure latency range")
    return lo, hi


def bind_exposure(frame, source):
    # Camera ROS headers from these drivers time host ingestion, not shutter exposure.
    frame["stamp_basis"] = "host_video_ingest"
    try:
        profile = read_document()["timing_profiles"][source]
        lo, hi = timing_bounds(profile)
        if (profile["frame_id"] != frame.get("frame_id")
                or profile["jpeg_size"] != [frame.get("jpeg_width"), frame.get("jpeg_height")]
                or type(frame.get("stamp_ns")) is not int):
            return
        frame.update(exposure_earliest_ns=frame["stamp_ns"] - math.ceil(hi * 1e6),
                     exposure_latest_ns=frame["stamp_ns"] - math.floor(lo * 1e6),
                     timing_profile_id=profile["id"])
    except (OSError, ValueError, TypeError, KeyError, OverflowError):
        return
