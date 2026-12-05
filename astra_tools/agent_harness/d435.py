from __future__ import annotations
import json
import threading
import time
import numpy as np
import zmq
from .schemas import DepthObservation, age_ms

class D435Subscriber:
    """Continuously drain the raw-z16 ZMQ stream used by hiking_deploy_g1."""
    def __init__(self, addr: str, width: int, height: int, grid_width: int = 85, grid_height: int = 48):
        if width <= 0 or height <= 0 or grid_width <= 0 or grid_height <= 0:
            raise ValueError("D435 image and grid dimensions must be positive")
        self.addr, self.width, self.height = addr, width, height
        self.grid_width, self.grid_height = min(grid_width, width), min(grid_height, height)
        self._ctx = zmq.Context.instance()
        self._latest: DepthObservation | None = None
        self._latest_source_clock = None
        self._latest_source_timestamp_valid = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._error: str | None = None
        self._thread = threading.Thread(target=self._run, name="d435-zmq-subscriber", daemon=True)
        self._thread.start()

    def _run(self):
        sock = self._ctx.socket(zmq.SUB)
        sock.setsockopt(zmq.RCVHWM, 4)
        sock.setsockopt(zmq.LINGER, 0)
        sock.setsockopt(zmq.SUBSCRIBE, b"")
        sock.connect(self.addr)
        frame_id = -1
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
                    if len(parts) == 1:
                        frame_id += 1
                        header = {"version": 1, "width": self.width, "height": self.height,
                                  "frame_id": frame_id, "capture_time_ns": now, "depth_scale": .001}
                        payload = parts[0]
                    elif len(parts) == 2:
                        header = json.loads(parts[0].decode("utf-8"))
                        if int(header.get("version", -1)) != 1 or header.get("dtype") != "uint16":
                            raise ValueError("unsupported D435 stream header")
                        payload = parts[1]
                    else:
                        raise ValueError("D435 packets must have one or two parts")
                    w, h = int(header["width"]), int(header["height"])
                    scale = float(header["depth_scale"])
                    if w <= 0 or h <= 0 or not np.isfinite(scale) or scale <= 0:
                        raise ValueError("invalid D435 stream dimensions or scale")
                    if len(payload) != w * h * np.dtype(np.uint16).itemsize:
                        raise ValueError("D435 payload length does not match header")
                    depth = np.frombuffer(payload, dtype=np.uint16).reshape(h, w).astype(np.float32) * scale
                    valid = np.isfinite(depth) & (depth > 0)
                    ys = np.linspace(0, h - 1, min(self.grid_height, h)).astype(np.int64)
                    xs = np.linspace(0, w - 1, min(self.grid_width, w)).astype(np.int64)
                    grid = depth[np.ix_(ys, xs)]
                    cy, cx = h // 2, w // 2
                    center = float(depth[cy, cx]) if valid[cy, cx] else None
                    obs = DepthObservation(
                        frame_id=int(header["frame_id"]), capture_time_ns=int(header["capture_time_ns"]),
                        receive_time_ns=now, width=w, height=h, depth_scale=scale,
                        min_m=float(depth[valid].min()) if valid.any() else 0.0,
                        max_m=float(depth[valid].max()) if valid.any() else 0.0,
                        valid_fraction=float(valid.mean()), center_m=center, age_ms=age_ms(now),
                        grid_width=grid.shape[1], grid_height=grid.shape[0],
                        depth_grid_m=grid.reshape(-1).astype(float).tolist(),
                    )
                    with self._lock:
                        self._latest = obs
                        clock = header.get("clock") if len(parts) == 2 else None
                        self._latest_source_clock = clock if isinstance(clock, str) else None
                        stamp = header.get("capture_time_ns")
                        self._latest_source_timestamp_valid = (
                            isinstance(stamp, int) and not isinstance(stamp, bool) and stamp > 0
                        ) if self._latest_source_clock in {"unix_time", "host_time"} else None
                    self._ready.set()
                    frame_id = max(frame_id, int(header["frame_id"]))
        except Exception as exc:
            self._error = str(exc)
            self._ready.set()
        finally:
            sock.close(0)

    def latest(self) -> dict | None:
        with self._lock:
            obs = self._latest
            if obs is None:
                return None
            result = obs.to_dict()
            result["age_ms"] = age_ms(obs.receive_time_ns)
            source_valid = self._latest_source_timestamp_valid
            source_age = (time.time_ns() - obs.capture_time_ns) / 1e6 if source_valid else None
            result.update(
                source_clock=self._latest_source_clock,
                source_timestamp_valid=source_valid,
                source_age_ms=source_age,
                source_fresh=(None if source_valid is None else
                              bool(source_valid and -250.0 <= source_age <= 500.0)),
                source_freshness_unknown=source_valid is None,
                source_freshness_limit_ms=500.0,
                source_future_tolerance_ms=250.0,
                source_timestamp_reference=("capture" if self._latest_source_clock == "unix_time" else
                                            "upstream_host" if self._latest_source_clock == "host_time" else
                                            "unknown"),
            )
            return result

    def wait_ready(self, timeout: float) -> bool:
        """Wait for a first frame or decoder failure, without opening a device."""
        return self._ready.wait(timeout)

    @property
    def error(self) -> str | None:
        return self._error

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.0)
