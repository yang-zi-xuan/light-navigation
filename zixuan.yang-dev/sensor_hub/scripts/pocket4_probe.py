#!/usr/bin/env python3
"""Probe and calibrate a DJI Osmo Pocket 4 in Webcam (UVC) mode.

Prints the UVC identity, video formats and gimbal/zoom controls. With --calibrate
it nudges pan and tilt by a few degrees, measures how far the image content
shifts (phase correlation), and prints the pocket4 config values: pan_sign,
tilt_sign and hfov_deg. The gimbal is returned to its starting position.

Stop the sensor collection first (the node owns the camera while it runs):
    systemctl --user stop astra-sensors
    python3 pocket4_probe.py --calibrate
"""
from __future__ import annotations

import argparse
import ctypes as C
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from sensor_hub import pocket4_device as dev  # noqa: E402


class FmtDesc(C.Structure):
    _fields_ = [("index", C.c_uint32), ("type", C.c_uint32), ("flags", C.c_uint32),
                ("description", C.c_char * 32), ("pixelformat", C.c_uint32),
                ("mbus_code", C.c_uint32), ("reserved", C.c_uint32 * 3)]


class FrmSize(C.Structure):
    _fields_ = [("index", C.c_uint32), ("pixel_format", C.c_uint32), ("type", C.c_uint32),
                ("width", C.c_uint32), ("height", C.c_uint32), ("rest", C.c_uint32 * 4),
                ("reserved", C.c_uint32 * 2)]


VIDIOC_ENUM_FMT = dev._ioc(3, 2, FmtDesc)
VIDIOC_ENUM_FRAMESIZES = dev._ioc(3, 74, FrmSize)


def fourcc(code: int) -> str:
    return "".join(chr((code >> (8 * i)) & 0xFF) for i in range(4))


def formats(camera: dev.Pocket4Device):
    result = []
    for index in range(32):
        try:
            desc = camera._ioctl(VIDIOC_ENUM_FMT, FmtDesc(index=index, type=1), "ENUM_FMT")
        except OSError:
            break
        sizes = []
        for size_index in range(64):
            try:
                size = camera._ioctl(VIDIOC_ENUM_FRAMESIZES,
                                     FrmSize(index=size_index, pixel_format=desc.pixelformat), "ENUM_FRAMESIZES")
            except OSError:
                break
            if size.type == 1:
                sizes.append("%dx%d" % (size.width, size.height))
        result.append({"fourcc": fourcc(desc.pixelformat), "description": dev._text(desc.description),
                       "sizes": sizes})
    return result


def grab(video, frames: int = 8):
    """Drop buffered frames, then return one grey frame."""
    frame = None
    for _ in range(frames):
        ok, frame = video.read()
        if not ok:
            raise RuntimeError("video read failed")
    return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32)


def measure(camera, video, control: str, delta_deg: float):
    start = camera.describe_controls()[control]["value"]
    before = grab(video)
    camera.set_control(control, start + int(round(delta_deg * 3600)))
    time.sleep(1.5)
    after = grab(video)
    camera.set_control(control, start)
    time.sleep(1.0)
    window = cv2.createHanningWindow(before.shape[::-1], cv2.CV_32F)
    (dx, dy), response = cv2.phaseCorrelate(before, after, window)
    return dx, dy, response


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--device", default="auto")
    parser.add_argument("--calibrate", action="store_true")
    parser.add_argument("--degrees", type=float, default=8.0, help="nudge size for calibration")
    args = parser.parse_args()
    path = dev.find_pocket4_device() if args.device == "auto" else args.device
    if path is None:
        sys.exit("Osmo Pocket 4 not found: power it on and choose Webcam on its screen")
    report = {"device": path}
    with dev.Pocket4Device(path) as camera:
        report["capability"] = camera.capability
        report["formats"] = formats(camera)
        report["controls"] = camera.describe_controls()
        print(json.dumps(report, indent=2, ensure_ascii=False))
        if not args.calibrate:
            return
        video = cv2.VideoCapture(path, cv2.CAP_V4L2)
        video.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        video.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        video.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        video.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not video.isOpened():
            sys.exit("could not open video")
        try:
            width = video.get(cv2.CAP_PROP_FRAME_WIDTH)
            pan_dx, pan_dy, pan_q = measure(camera, video, "pan_absolute", args.degrees)
            tilt_dx, tilt_dy, tilt_q = measure(camera, video, "tilt_absolute", args.degrees)
        finally:
            video.release()
    # Raw pan increased by +delta. Content moving right (dx > 0) means the camera
    # turned left, which is pan > 0 in the robot-facing convention.
    result = {
        "pan_shift_px": round(pan_dx, 1), "pan_quality": round(pan_q, 3),
        "tilt_shift_px": round(tilt_dy, 1), "tilt_quality": round(tilt_q, 3),
        "pan_sign": 1 if pan_dx > 0 else -1,
        # Content moving down (dy > 0) means the camera looked up: tilt > 0.
        "tilt_sign": 1 if tilt_dy > 0 else -1,
        "hfov_deg": round(width * args.degrees / abs(pan_dx), 1) if abs(pan_dx) > 1 else None,
        "note": "quality below ~0.1 means a featureless scene; aim at a textured view and rerun",
    }
    print(json.dumps({"calibration": result}, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
