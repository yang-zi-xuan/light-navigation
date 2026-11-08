"""Pure Pocket 4 view math: robot-facing gimbal angles, field of view and digital zoom.

No ROS or device access, so it is testable anywhere. pan > 0 looks to the robot's
left and tilt > 0 looks up; 0/0 is the installed forward direction.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Tuple

import cv2
import numpy as np


ARCSEC_PER_DEG = 3600.0


@dataclass(frozen=True)
class ViewCalibration:
    """Map between UVC raw units and the robot-facing angles of Pocket4State."""
    # UVC pan grows clockwise seen from above (view turns right); robot-facing pan grows left.
    pan_sign: float = -1.0
    tilt_sign: float = 1.0
    pan_zero_deg: float = 0.0
    tilt_zero_deg: float = 0.0
    zoom_raw_per_ratio: float = 100.0
    hfov_deg: float = 80.0
    digital_zoom_max: float = 4.0

    def validate(self) -> None:
        if self.pan_sign not in (1.0, -1.0) or self.tilt_sign not in (1.0, -1.0):
            raise ValueError("pocket4 pan_sign and tilt_sign must be 1 or -1")
        for value in (self.pan_zero_deg, self.tilt_zero_deg, self.zoom_raw_per_ratio,
                      self.hfov_deg, self.digital_zoom_max):
            if not math.isfinite(value):
                raise ValueError("pocket4 calibration values must be finite")
        if self.zoom_raw_per_ratio <= 0 or not 0 < self.hfov_deg < 180 or self.digital_zoom_max < 1:
            raise ValueError("pocket4 zoom/fov calibration is out of range")

    def angle(self, axis: str, raw: int) -> float:
        sign, zero = self._axis(axis)
        return sign * (raw / ARCSEC_PER_DEG - zero)

    def raw(self, axis: str, degrees: float) -> int:
        sign, zero = self._axis(axis)
        return int(round((sign * degrees + zero) * ARCSEC_PER_DEG))

    def angle_range(self, axis: str, raw_min: int, raw_max: int) -> Tuple[float, float]:
        a, b = self.angle(axis, raw_min), self.angle(axis, raw_max)
        return (min(a, b), max(a, b))

    def _axis(self, axis: str) -> Tuple[float, float]:
        if axis == "pan":
            return self.pan_sign, self.pan_zero_deg
        if axis == "tilt":
            return self.tilt_sign, self.tilt_zero_deg
        raise ValueError("axis must be pan or tilt")

    def hfov_at(self, zoom_ratio: float) -> float:
        ratio = max(1.0, zoom_ratio)
        return math.degrees(2 * math.atan(math.tan(math.radians(self.hfov_deg) / 2) / ratio))


def digital_zoom(frame: np.ndarray, ratio: float) -> np.ndarray:
    """Centre crop by ratio, resized back to the input size; 1.0 returns the frame."""
    if ratio <= 1.0 + 1e-6:
        return frame
    height, width = frame.shape[:2]
    crop_w, crop_h = max(2, int(round(width / ratio))), max(2, int(round(height / ratio)))
    x0, y0 = (width - crop_w) // 2, (height - crop_h) // 2
    return cv2.resize(frame[y0:y0 + crop_h, x0:x0 + crop_w], (width, height), interpolation=cv2.INTER_LINEAR)


def clamp(value: float, low: float, high: float) -> Tuple[float, bool]:
    clamped = min(high, max(low, value))
    return clamped, clamped != value
