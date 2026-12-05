from __future__ import annotations
from dataclasses import asdict, dataclass
from typing import Any
import time

@dataclass
class DepthObservation:
    frame_id: int
    capture_time_ns: int
    receive_time_ns: int
    width: int
    height: int
    depth_scale: float
    min_m: float
    max_m: float
    valid_fraction: float
    center_m: float | None
    age_ms: float
    grid_width: int
    grid_height: int
    depth_grid_m: list[float]
    def to_dict(self) -> dict[str, Any]: return asdict(self)

@dataclass
class PointCloudObservation:
    topic: str
    frame_id: str
    stamp_ns: int
    receive_time_ns: int
    point_count: int
    fields: list[str]
    sample_bounds_xyz_m: dict[str, float] | None
    sample_xyz_m: list[list[float]]
    age_ms: float
    def to_dict(self) -> dict[str, Any]: return asdict(self)

@dataclass
class ImuObservation:
    topic: str
    frame_id: str
    stamp_ns: int
    receive_time_ns: int
    linear_acceleration_m_s2: list[float]
    angular_velocity_rad_s: list[float]
    orientation_xyzw: list[float]
    age_ms: float
    def to_dict(self) -> dict[str, Any]: return asdict(self)

@dataclass
class JoystickObservation:
    topic: str
    receive_time_ns: int
    axes: dict[str, float]
    buttons_mask: int
    pressed: list[str]
    age_ms: float
    def to_dict(self) -> dict[str, Any]: return asdict(self)

def age_ms(receive_ns: int) -> float:
    return max(0.0, (time.monotonic_ns() - receive_ns) / 1e6)
