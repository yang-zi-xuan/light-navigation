"""Thread-safe bounded sample storage.

The ROS callback path only performs the configured sampling decision and a
bounded append.  Query methods return immutable tuples of Snapshot objects so
readers never hold the buffer lock while processing an image or point cloud.
"""
from __future__ import annotations

import copy
import math
import threading
import time
from collections import deque
from typing import Any, Deque, Iterable, List, Optional, Tuple

from .messages import BufferStats, SampleMeta, Snapshot


def _now_ns() -> int:
    return time.time_ns()


def _estimate_size(value: Any) -> int:
    data = getattr(value, "data", None)
    if data is not None:
        try:
            return len(data)
        except TypeError:
            pass
    try:
        return len(value)
    except (TypeError, AttributeError):
        return 1


class RingBuffer:
    """A bounded, sampled, optionally time-retained buffer."""

    def __init__(
        self,
        name: str,
        capacity: int = 1,
        sample_hz: float = 0.0,
        retention_seconds: float = 0.0,
        max_bytes: int = 0,
        drop_policy: str = "drop_oldest",
        copy_values: bool = True,
    ) -> None:
        sample_hz = float(sample_hz)
        retention_seconds = float(retention_seconds)
        max_bytes = int(max_bytes)
        if int(capacity) < 1:
            raise ValueError("capacity must be >= 1")
        if (not math.isfinite(float(sample_hz)) or not math.isfinite(float(retention_seconds))
                or sample_hz < 0 or retention_seconds < 0 or max_bytes < 0):
            raise ValueError("sample_hz and retention_seconds must be finite; all limits must be >= 0")
        if drop_policy != "drop_oldest":
            raise ValueError("only drop_oldest is supported")
        self.name = name
        self.capacity = int(capacity)
        self.sample_hz = float(sample_hz)
        self.retention_seconds = float(retention_seconds)
        self.max_bytes = int(max_bytes)
        self.drop_policy = drop_policy
        self.copy_values = bool(copy_values)
        self._items: Deque[Tuple[Snapshot, int]] = deque()
        self._lock = threading.RLock()
        self._last_sample_receive_ns: Optional[int] = None
        self._bytes = 0
        self._next_sequence = 1
        self._received_count = 0
        self._sampled_out_count = 0
        self._dropped_count = 0
        self._input_times: Deque[int] = deque(maxlen=128)
        self._buffer_times: Deque[int] = deque(maxlen=128)
        self._last_error = ""

    @property
    def sample_period_ns(self) -> int:
        return int(1_000_000_000 / self.sample_hz) if self.sample_hz > 0 else 0

    def append(self, value: Any, meta: SampleMeta, size_bytes: Optional[int] = None) -> Optional[Snapshot]:
        receive_ns = int(meta.receive_timestamp_ns)
        with self._lock:
            self._received_count += 1
            self._input_times.append(receive_ns)
            period = self.sample_period_ns
            if period and self._last_sample_receive_ns is not None:
                if receive_ns - self._last_sample_receive_ns < period:
                    self._sampled_out_count += 1
                    return None
            self._last_sample_receive_ns = receive_ns
            sequence = self._next_sequence
            self._next_sequence += 1
            stored_meta = SampleMeta(
                source_topic=meta.source_topic,
                message_type=meta.message_type,
                sensor_timestamp_ns=meta.sensor_timestamp_ns,
                receive_timestamp_ns=receive_ns,
                sequence=sequence,
                valid=meta.valid,
                time_source=meta.time_source,
            )
            stored_value = copy.deepcopy(value) if self.copy_values else value
            snapshot = Snapshot(stored_value, stored_meta, max(0.0, (_now_ns() - receive_ns) / 1e9))
            item_bytes = max(1, int(size_bytes if size_bytes is not None else _estimate_size(stored_value)))
            self._items.append((snapshot, item_bytes))
            self._bytes += item_bytes
            self._buffer_times.append(receive_ns)
            self._prune_locked(receive_ns)
            return snapshot

    def _prune_locked(self, now_receive_ns: int) -> None:
        cutoff = now_receive_ns - int(self.retention_seconds * 1e9) if self.retention_seconds else None
        while self._items and (
            len(self._items) > self.capacity
            or (cutoff is not None and self._items[0][0].receive_timestamp_ns < cutoff)
            or (self.max_bytes and self._bytes > self.max_bytes)
        ):
            _, size = self._items.popleft()
            self._bytes -= size
            self._dropped_count += 1

    def latest(self, max_age_seconds: Optional[float] = None) -> Optional[Snapshot]:
        with self._lock:
            if not self._items:
                return None
            item = self._items[-1][0]
            age = max(0.0, (_now_ns() - item.receive_timestamp_ns) / 1e9)
            if max_age_seconds is not None and age > max_age_seconds:
                return None
        return self._copy_snapshot(item, age)

    def last_n(self, count: int) -> Tuple[Snapshot, ...]:
        if count < 0:
            raise ValueError("count must be >= 0")
        with self._lock:
            items = tuple(item[0] for item in list(self._items)[-count:]) if count else ()
        return tuple(self._copy_snapshot(item) for item in items)

    def range(self, start_ns: Optional[int] = None, end_ns: Optional[int] = None) -> Tuple[Snapshot, ...]:
        if start_ns is not None and end_ns is not None and start_ns > end_ns:
            raise ValueError("start_ns must be <= end_ns")
        with self._lock:
            result = []
            for item, _ in self._items:
                stamp = item.sensor_timestamp_ns or item.receive_timestamp_ns
                if start_ns is not None and stamp < start_ns:
                    continue
                if end_ns is not None and stamp > end_ns:
                    continue
                result.append(item)
        return tuple(self._copy_snapshot(item) for item in result)

    def nearest(self, timestamp_ns: int, max_delta_ns: Optional[int] = None) -> Optional[Snapshot]:
        if max_delta_ns is not None and max_delta_ns < 0:
            raise ValueError("max_delta_ns must be >= 0")
        with self._lock:
            if not self._items:
                return None
            item = min(
                (entry[0] for entry in self._items),
                key=lambda entry: abs((entry.sensor_timestamp_ns or entry.receive_timestamp_ns) - timestamp_ns),
            )
            delta = abs((item.sensor_timestamp_ns or item.receive_timestamp_ns) - timestamp_ns)
            if max_delta_ns is not None and delta > max_delta_ns:
                return None
        return self._copy_snapshot(item)

    def _copy_snapshot(self, item: Snapshot, age_seconds: Optional[float] = None) -> Snapshot:
        """Return a detached read snapshot without holding the buffer lock."""
        data = copy.deepcopy(item.data) if self.copy_values else item.data
        if age_seconds is None:
            age_seconds = max(0.0, (_now_ns() - item.receive_timestamp_ns) / 1e9)
        return Snapshot(data, item.meta, age_seconds)

    def clear(self) -> None:
        with self._lock:
            self._items.clear()
            self._bytes = 0

    def set_error(self, error: str) -> None:
        with self._lock:
            self._last_error = str(error)

    @staticmethod
    def _rate(times: Iterable[int]) -> Optional[float]:
        values = list(times)
        if len(values) < 2 or values[-1] <= values[0]:
            return None
        return (len(values) - 1) * 1e9 / float(values[-1] - values[0])

    def stats(self) -> BufferStats:
        with self._lock:
            latest = self._items[-1][0] if self._items else None
            oldest = self._items[0][0] if self._items else None
            latest_age = None
            if latest is not None:
                latest_age = max(0.0, (_now_ns() - latest.receive_timestamp_ns) / 1e9)
            return BufferStats(
                name=self.name,
                size=len(self._items),
                capacity=self.capacity,
                received_count=self._received_count,
                buffered_count=len(self._items),
                sampled_out_count=self._sampled_out_count,
                dropped_count=self._dropped_count,
                latest_sensor_timestamp_ns=latest.sensor_timestamp_ns if latest else None,
                latest_receive_timestamp_ns=latest.receive_timestamp_ns if latest else None,
                oldest_receive_timestamp_ns=oldest.receive_timestamp_ns if oldest else None,
                latest_valid=latest.valid if latest else None,
                bytes_used=self._bytes,
                input_hz=self._rate(self._input_times),
                buffered_hz=self._rate(self._buffer_times),
                latest_age_seconds=latest_age,
                last_error=self._last_error,
            )
