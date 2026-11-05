# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Legged Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.
#
# This file contains code derived from Isaac Lab Project (BSD-3-Clause license)
# with modifications by Legged Lab Project (BSD-3-Clause license).

from __future__ import annotations

import time
import threading
from collections import deque
from dataclasses import dataclass, replace

import numpy as np

DEPTH_PROTOCOL_VERSION = 1


@dataclass(frozen=True)
class DepthFrame:
    """One optical-Z depth capture in metres."""

    frame_id: int
    capture_time_ns: int
    arrival_time_ns: int
    depth_m: np.ndarray
    clock: str = "monotonic"
    processed_depth: np.ndarray | None = None
    processed_time_ns: int = 0

    def __post_init__(self) -> None:
        depth = np.asarray(self.depth_m)
        if depth.ndim != 2:
            raise ValueError(f"depth_m must be a 2-D image, got shape {depth.shape}")
        if depth.dtype != np.float32:
            object.__setattr__(self, "depth_m", depth.astype(np.float32))


class DepthFrameHistory:
    """Capture-event history used by the D435 student.

    Frames are appended only when a new capture arrives. Duplicate or out-of-order
    frame ids are rejected rather than being treated as fresh observations.
    """

    def __init__(self, capacity: int = 120, preprocess_options: dict | None = None):
        if capacity < 10:
            raise ValueError("Depth history capacity must be at least 10 frames")
        self._frames: deque[DepthFrame] = deque(maxlen=capacity)
        self._lock = threading.RLock()
        self.preprocess_options = preprocess_options
        self.duplicate_frames = 0
        self.out_of_order_frames = 0
        self.missing_frames = 0

    def append(self, frame: DepthFrame) -> bool:
        if self.preprocess_options is not None:
            processed = preprocess_d435_depth(frame.depth_m, **self.preprocess_options)
            processed.setflags(write=False)
            frame = replace(frame, processed_depth=processed, processed_time_ns=time.monotonic_ns())
        with self._lock:
            if self._frames:
                previous_id = self._frames[-1].frame_id
                if frame.frame_id == previous_id:
                    self.duplicate_frames += 1
                    return False
                if frame.frame_id < previous_id:
                    self.out_of_order_frames += 1
                    return False
                self.missing_frames += max(0, frame.frame_id - previous_id - 1)
            self._frames.append(frame)
            return True

    def clear(self) -> None:
        with self._lock:
            self._frames.clear()
            self.duplicate_frames = 0
            self.out_of_order_frames = 0
            self.missing_frames = 0

    def __len__(self) -> int:
        with self._lock:
            return len(self._frames)

    @property
    def latest(self) -> DepthFrame | None:
        with self._lock:
            return self._frames[-1] if self._frames else None

    def is_ready(
        self,
        history_length: int = 4,
        stride: int = 3,
        max_age_s: float | None = None,
        now_ns: int | None = None,
        capture_frequency_hz: float | None = None,
        sample_offsets: tuple[int, ...] | None = None,
    ) -> bool:
        with self._lock:
            offsets = sample_offsets if sample_offsets is not None else tuple(i * stride for i in range(history_length))
            required = 1 + offsets[-1]
            if len(self._frames) < required:
                return False
            try:
                sampled = self.sample(history_length=history_length, stride=stride, sample_offsets=offsets)
            except RuntimeError:
                return False
            latest = self._frames[-1]
            if any(frame.clock != latest.clock for frame in sampled):
                return False
            if capture_frequency_hz is not None:
                expected = np.diff(offsets) / capture_frequency_hz
                gaps = -np.diff([frame.capture_time_ns for frame in sampled]) / 1e9
                if np.any(np.abs(gaps - expected) > 1.0 / capture_frequency_hz):
                    return False
            if max_age_s is None:
                return True
            if latest.clock == "unix_time":
                now_ns = time.time_ns()
            elif latest.clock == "monotonic":
                now_ns = time.monotonic_ns()
            elif latest.clock != "mujoco_sim_time" or now_ns is None:
                return False
            age_ns = now_ns - latest.capture_time_ns
            return -1_000_000 <= age_ns <= int(max_age_s * 1e9)

    def sample(
        self, history_length: int = 4, stride: int = 3, sample_offsets: tuple[int, ...] | None = None
    ) -> list[DepthFrame]:
        """Return newest-to-oldest captures at the requested frame offsets."""
        with self._lock:
            offsets = sample_offsets if sample_offsets is not None else tuple(i * stride for i in range(history_length))
            required = 1 + offsets[-1]
            if len(self._frames) < required:
                raise RuntimeError(f"Need {required} captured depth frames, have {len(self._frames)}")
            frames = list(self._frames)
            by_id = {frame.frame_id: frame for frame in frames}
            latest_id = frames[-1].frame_id
            expected_ids = [latest_id - offset for offset in offsets]
            if any(frame_id not in by_id for frame_id in expected_ids):
                raise RuntimeError(f"Depth history is missing required capture ids {expected_ids}")
            return [by_id[frame_id] for frame_id in expected_ids]


def preprocess_d435_depth(
    depth_m: np.ndarray,
    output_size: tuple[int, int] = (85, 48),
    min_depth_m: float = 0.2,
    max_depth_m: float = 5.0,
    norm_divisor: float | None = None,
) -> np.ndarray:
    """Apply the deterministic training-time D435 preprocessing contract.

    ``output_size`` is ``(width, height)``. Invalid and out-of-range pixels become zero.
    """
    image = np.asarray(depth_m, dtype=np.float32)
    if image.ndim != 2:
        raise ValueError(f"depth_m must be 2-D, got shape {image.shape}")
    norm_divisor = max_depth_m if norm_divisor is None else norm_divisor
    if not np.isfinite(norm_divisor) or norm_divisor <= 0.0:
        raise ValueError("norm_divisor must be a finite positive number")
    width, height = output_size
    if image.shape != (height, width):
        try:
            import cv2
        except ImportError as exc:
            raise RuntimeError("OpenCV is required when D435 depth needs resizing") from exc
        image = cv2.resize(image, (width, height), interpolation=cv2.INTER_NEAREST)
    valid = np.isfinite(image) & (image >= min_depth_m) & (image <= max_depth_m)
    output = np.zeros((height, width), dtype=np.float32)
    output[valid] = image[valid] / norm_divisor
    return output


def build_d435_history(
    history: DepthFrameHistory,
    output_size: tuple[int, int] = (85, 48),
    history_length: int = 4,
    stride: int = 3,
    min_depth_m: float = 0.2,
    max_depth_m: float = 5.0,
    norm_divisor: float | None = None,
    frames: list[DepthFrame] | None = None,
    sample_offsets: tuple[int, ...] | None = None,
) -> np.ndarray:
    frames = (
        history.sample(history_length=history_length, stride=stride, sample_offsets=sample_offsets)
        if frames is None else frames
    )
    return np.stack(
        [
            frame.processed_depth if frame.processed_depth is not None else preprocess_d435_depth(
                frame.depth_m,
                output_size=output_size,
                min_depth_m=min_depth_m,
                max_depth_m=max_depth_m,
                norm_divisor=norm_divisor,
            )
            for frame in frames
        ],
        axis=0,
    )
