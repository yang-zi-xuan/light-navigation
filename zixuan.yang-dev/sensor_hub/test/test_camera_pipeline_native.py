"""Native GStreamer checks using synthetic pixels, never the phone."""
import shutil
import subprocess

import pytest


pytestmark = pytest.mark.skipif(not shutil.which("gst-launch-1.0"), reason="requires native GStreamer")


def run_pipeline(parts):
    result = subprocess.run(["gst-launch-1.0", "-q"] + parts,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=8)
    assert result.returncode == 0, result.stderr.decode(errors="replace")
    return result.stdout


def test_unknown_input_rate_can_be_filtered_without_duplicate_frames():
    output = run_pipeline([
        "videotestsrc", "num-buffers=90", "!", "video/x-raw,width=64,height=36,framerate=30/1",
        "!", "capssetter", "caps=video/x-raw,framerate=0/1",
        "!", "capssetter", "caps=video/x-raw,framerate=30/1",
        "!", "videorate", "drop-only=true", "!", "video/x-raw,framerate=1/1",
        "!", "videoconvert", "!", "video/x-raw,format=BGR", "!", "fdsink", "fd=1", "sync=false",
    ])
    assert len(output) == 3 * 64 * 36 * 3


def test_actual_gstreamer_bgr_rows_are_aligned_to_four_bytes():
    output = run_pipeline([
        "videotestsrc", "num-buffers=2", "pattern=solid-color", "foreground-color=0xff112233",
        "!", "video/x-raw,format=BGR,width=1,height=2,framerate=1/1",
        "!", "fdsink", "fd=1", "sync=false",
    ])
    assert len(output) == 2 * 2 * 4
    assert [output[i:i+3] for i in range(0, len(output), 4)] == [b"\x33\x22\x11"] * 4
