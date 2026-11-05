"""Bounded handoff: a slow consumer always takes the newest complete frame."""
from __future__ import annotations

import threading


class LatestFrame:
    def __init__(self):
        self._condition = threading.Condition()
        self._pending = None
        self._closed = False
        self._replaced = 0

    def put(self, frame):
        with self._condition:
            if self._closed:
                return False
            if self._pending is not None:
                self._replaced += 1
            self._pending = frame
            self._condition.notify()
            return True

    def take(self, timeout=0.25):
        with self._condition:
            self._condition.wait_for(lambda: self._pending is not None or self._closed, timeout)
            frame, self._pending = self._pending, None
            return frame

    def clear(self):
        with self._condition:
            self._pending = None

    def close(self):
        with self._condition:
            self._closed = True
            self._pending = None
            self._condition.notify_all()

    @property
    def closed(self):
        with self._condition:
            return self._closed

    @property
    def replaced_count(self):
        with self._condition:
            return self._replaced
