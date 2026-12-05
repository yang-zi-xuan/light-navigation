from __future__ import annotations
import json
import threading
import time
import numpy as np
import zmq
from .schemas import age_ms


def parse_rgb_packet(parts) -> tuple[dict, np.ndarray]:
    """Decode one depth-style RGB packet: JSON header plus contiguous rgb8 bytes."""
    if len(parts) != 2:
        raise ValueError("RGB packets must have a header and a payload")
    header = json.loads(parts[0].decode("utf-8"))
    if int(header.get("version", -1)) != 1 or header.get("dtype") != "uint8" or header.get("encoding") != "rgb8":
        raise ValueError("unsupported RGB stream header")
    width, height = int(header["width"]), int(header["height"])
    channels = int(header.get("channels", 3))
    if width <= 0 or height <= 0 or channels != 3:
        raise ValueError("invalid RGB stream dimensions")
    payload = parts[1]
    if len(payload) != width * height * channels:
        raise ValueError("RGB payload length does not match header")
    rgb = np.array(np.frombuffer(payload, dtype=np.uint8).reshape(height, width, channels), copy=True)
    meta = {
        "frame_id": int(header.get("frame_id", 0)),
        "capture_time_ns": int(header.get("capture_time_ns", 0)),
        "clock": header.get("clock"),
        "width": width,
        "height": height,
        "encoding": "rgb8",
        "source": "zmq",
    }
    return meta, rgb


class RgbZmqSubscriber:
    """Keep the latest RealSense RGB frame from the capture process."""

    def __init__(self, addr: str):
        self.addr = addr
        self._ctx = zmq.Context.instance()
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._meta: dict | None = None
        self._rgb: np.ndarray | None = None
        self._error: str | None = None
        self._thread = threading.Thread(target=self._run, name="realsense-rgb-zmq", daemon=True)
        self._thread.start()

    def _run(self):
        sock = self._ctx.socket(zmq.SUB)
        sock.setsockopt(zmq.RCVHWM, 2)
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.SUBSCRIBE, b"")
        sock.connect(self.addr)
        try:
            while not self._stop.is_set():
                if sock.poll(100, zmq.POLLIN) == 0:
                    continue
                while True:
                    try:
                        parts = sock.recv_multipart(zmq.NOBLOCK)
                    except zmq.Again:
                        break
                    now = time.monotonic_ns()
                    meta, rgb = parse_rgb_packet(parts)
                    meta["topic"] = self.addr
                    meta["receive_time_ns"] = now
                    meta["age_ms"] = age_ms(now)
                    with self._lock:
                        self._meta = meta
                        self._rgb = rgb
                        self._error = None
        except Exception as exc:
            self._error = str(exc)
        finally:
            sock.close(0)

    def meta(self) -> dict | None:
        with self._lock:
            if self._meta is None:
                return None
            record = dict(self._meta)
        record["age_ms"] = age_ms(record["receive_time_ns"])
        return record

    def latest_rgb(self):
        with self._lock:
            if self._meta is None or self._rgb is None:
                return None
            record = dict(self._meta)
            rgb = self._rgb
        record["age_ms"] = age_ms(record["receive_time_ns"])
        return record, rgb

    @property
    def error(self) -> str | None:
        return self._error

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
