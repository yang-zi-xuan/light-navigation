"""Receipt-based adapter health independent of ROS and sensor clock domains."""
from __future__ import annotations

import math
import time


class StreamHealth:
    def __init__(self, streams, stale_after_sec: float = 2.0):
        self.stale_after_sec = float(stale_after_sec)
        if not math.isfinite(self.stale_after_sec) or self.stale_after_sec <= 0:
            raise ValueError("stale_after_sec must be finite and positive")
        self._received = {name: None for name in streams}

    def received(self, stream: str) -> None:
        self._received[stream] = time.monotonic()

    def snapshot(self):
        now = time.monotonic()
        ages = {name: None if received is None else max(0.0, now - received)
                for name, received in self._received.items()}
        waiting = [name for name, age in ages.items() if age is None]
        stale = [name for name, age in ages.items()
                 if age is not None and age > self.stale_after_sec]
        unavailable = waiting + stale
        message = "receiving" if not unavailable else "waiting/stale streams: " + ", ".join(unavailable)
        return message, unavailable, {
            "stream_ages_seconds": ages,
            "waiting_streams": waiting,
            "stale_streams": stale,
            "stale_after_sec": self.stale_after_sec,
        }
