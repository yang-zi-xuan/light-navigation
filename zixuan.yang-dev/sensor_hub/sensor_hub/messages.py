"""Data structures shared by publishers, buffers and future clients."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Optional


@dataclass(frozen=True)
class SampleMeta:
    source_topic: str
    message_type: str
    sensor_timestamp_ns: Optional[int]
    receive_timestamp_ns: int
    sequence: int
    valid: bool = True
    time_source: str = "receive"


@dataclass(frozen=True)
class Snapshot:
    data: Any
    meta: SampleMeta
    age_seconds: float

    @property
    def sensor_timestamp_ns(self) -> Optional[int]:
        return self.meta.sensor_timestamp_ns

    @property
    def receive_timestamp_ns(self) -> int:
        return self.meta.receive_timestamp_ns

    @property
    def sequence(self) -> int:
        return self.meta.sequence

    @property
    def valid(self) -> bool:
        return self.meta.valid


@dataclass(frozen=True)
class BufferStats:
    name: str
    size: int
    capacity: int
    received_count: int
    buffered_count: int
    sampled_out_count: int
    dropped_count: int
    latest_sensor_timestamp_ns: Optional[int]
    latest_receive_timestamp_ns: Optional[int]
    oldest_receive_timestamp_ns: Optional[int]
    latest_valid: Optional[bool]
    bytes_used: int
    input_hz: Optional[float]
    buffered_hz: Optional[float]
    latest_age_seconds: Optional[float]
    last_error: str = ""

    def as_dict(self) -> dict:
        return {
            "name": self.name,
            "size": self.size,
            "capacity": self.capacity,
            "received_count": self.received_count,
            "buffered_count": self.buffered_count,
            "sampled_out_count": self.sampled_out_count,
            "dropped_count": self.dropped_count,
            "latest_sensor_timestamp_ns": self.latest_sensor_timestamp_ns,
            "latest_receive_timestamp_ns": self.latest_receive_timestamp_ns,
            "oldest_receive_timestamp_ns": self.oldest_receive_timestamp_ns,
            "latest_valid": self.latest_valid,
            "bytes_used": self.bytes_used,
            "input_hz": self.input_hz,
            "buffered_hz": self.buffered_hz,
            "latest_age_seconds": self.latest_age_seconds,
            "last_error": self.last_error,
        }
