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

import json
import threading
import time

import numpy as np
from instinct_onboard.ros_nodes.camera_base import CameraBase
from instinct_onboard.ros_nodes.depth_history import (
    DEPTH_PROTOCOL_VERSION,
    DepthFrame,
    DepthFrameHistory,
)


class ZMQCamera(CameraBase):
    """Depth camera fed by a remote ZMQ raw-z16 stream instead of local hardware.

    Designed for off-board (laptop) inference against a Unitree G1 whose Jetson
    runs ``gx_loco_deploy/stream_depth.py`` (``g1_depth_stream.service``): that
    service broadcasts raw ``z16`` (uint16, millimetres) depth frames over a
    ZMQ PUB socket. This class subscribes to it and presents the frames through
    the standard :class:`CameraBase` interface, so entry scripts can swap it in
    for :class:`~instinct_onboard.ros_nodes.realsense.RealsenseMPCamera` with no
    other changes::

        class G1ParkourLaptopNode(ZMQCamera, UnitreeNode):
            ...

    Conversion performed per frame (all on the receiving side — the robot's
    stream is consumed as-is):

    1. ``uint16`` millimetres -> ``float32`` metres (``zmq_depth_scale``);
    2. optional nearest-neighbour resize from the stream resolution
       (``zmq_frame_shape``) to ``depth_resolution``, so downstream consumers
       see the same raw resolution the original onboard script used.

    Versioned multipart packets preserve every capture needed by the D435
    student's 60 Hz history. Legacy single-part raw-z16 packets remain
    supported for the original Hiking policy.
    """

    def __init__(
        self,
        *args,
        zmq_addr: str = "tcp://192.168.123.164:5555",
        history_zmq_addr: str | None = None,
        zmq_frame_shape: tuple[int, int] = (
            848,
            480,
        ),  # (width, height) of the raw stream
        zmq_depth_scale: float = 0.001,  # uint16 raw -> metres (D435 depth scale)
        background_receive: bool = False,
        depth_preprocess_options: dict | None = None,
        depth_resolution: tuple[int, int] = (
            480,
            270,
        ),  # (width, height) presented to consumers
        **kwargs,
    ):
        super().__init__(*args, depth_resolution=depth_resolution, **kwargs)
        self.zmq_addr = zmq_addr
        self.history_zmq_addr = history_zmq_addr
        self.zmq_frame_shape = tuple(zmq_frame_shape)
        self.zmq_depth_scale = float(zmq_depth_scale)
        self._zmq_expected_bytes = self.zmq_frame_shape[0] * self.zmq_frame_shape[1] * 2  # z16
        self._zmq_frame_count = 0
        self._last_refreshed_frame_count = 0
        self._background_receive = background_receive
        self._camera_worker_error = None
        self.depth_history = DepthFrameHistory(capacity=120, preprocess_options=depth_preprocess_options)
        self.hiking_depth_processor = None
        self.hiking_depth_frame = None

        # Start from a zero frame (like RealsenseMPCamera's zero-initialised
        # shared memory) so get_depth_image() never returns None; entry
        # scripts should still gate startup on has_received_depth_frame.
        self._depth_data = np.zeros(self.depth_resolution[::-1], dtype=np.float32)
        import cv2

        self._cv2 = cv2

        import zmq  # imported here so the module stays importable without pyzmq

        self._zmq = zmq
        self._zmq_ctx = None
        self._zmq_sock = None
        self._history_zmq_sock = None
        if background_receive:
            self._camera_worker_stop = threading.Event()
            self._camera_worker = threading.Thread(target=self._camera_loop, daemon=True)
            self._camera_worker.start()
        else:
            self._open_zmq()

    def _open_zmq(self):
        zmq = self._zmq
        self._zmq_ctx = zmq.Context()
        self._zmq_sock = self._zmq_ctx.socket(zmq.SUB)
        self._zmq_sock.setsockopt(zmq.RCVHWM, 120)
        self._zmq_sock.setsockopt(zmq.SUBSCRIBE, b"")
        self._zmq_sock.connect(self.zmq_addr)
        self._history_zmq_sock = None
        if self.history_zmq_addr:
            self._history_zmq_sock = self._zmq_ctx.socket(zmq.SUB)
            self._history_zmq_sock.setsockopt(zmq.RCVHWM, 120)
            self._history_zmq_sock.setsockopt(zmq.SUBSCRIBE, b"")
            self._history_zmq_sock.connect(self.history_zmq_addr)

    @property
    def has_received_depth_frame(self) -> bool:
        """True once at least one real frame has arrived from the stream."""
        return self._zmq_frame_count > 0

    def refresh_camera_data(self) -> bool:
        """Return whether a new background frame arrived, or poll synchronously."""
        if self._background_receive:
            if self._camera_worker_error is not None:
                raise RuntimeError("ZMQ camera receiver stopped") from self._camera_worker_error
            count = self._zmq_frame_count
            refreshed = count != self._last_refreshed_frame_count
            self._last_refreshed_frame_count = count
            return refreshed
        return self._drain_camera_data()

    def _camera_loop(self):
        try:
            self._open_zmq()
            poller = self._zmq.Poller()
            poller.register(self._zmq_sock, self._zmq.POLLIN)
            if self._history_zmq_sock is not None:
                poller.register(self._history_zmq_sock, self._zmq.POLLIN)
            while not self._camera_worker_stop.is_set():
                poller.poll(20)
                self._drain_camera_data()
        except Exception as exc:
            self._camera_worker_error = exc
        finally:
            self._close_zmq()

    def _drain_camera_data(self) -> bool:
        """Non-blocking poll of the ZMQ stream.

        Returns True when a new frame was received and stored into
        ``_depth_data``; False when no new frame is available (the previous
        frame is kept, which is the expected steady-state when the control
        loop runs faster than the stream).
        """
        refreshed = False
        while True:
            try:
                parts = self._zmq_sock.recv_multipart(self._zmq.NOBLOCK)
            except self._zmq.Again:
                break
            try:
                frame = self._decode_frame(parts)
            except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
                self._try_log("warn", f"ZMQCamera: invalid depth packet dropped: {exc}")
                continue
            if self._history_zmq_sock is None and not self.depth_history.append(frame):
                continue
            depth_m = frame.depth_m
            if depth_m.shape[::-1] != tuple(self.depth_resolution):
                depth_m = self._cv2.resize(
                    depth_m,
                    tuple(self.depth_resolution),
                    interpolation=self._cv2.INTER_NEAREST,
                )
            self._depth_data = depth_m
            processor = self.hiking_depth_processor
            if processor is not None:
                self.hiking_depth_frame = processor(depth_m)
            self._zmq_frame_count += 1
            refreshed = True
            if self._zmq_frame_count == 1:
                self._try_log(
                    "info",
                    f"ZMQCamera: first depth frame received from {self.zmq_addr}.",
                )
        if self._history_zmq_sock is not None:
            while True:
                try:
                    parts = self._history_zmq_sock.recv_multipart(self._zmq.NOBLOCK)
                except self._zmq.Again:
                    break
                try:
                    frame = self._decode_frame(parts)
                except (KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
                    self._try_log("warn", f"ZMQCamera: invalid history packet dropped: {exc}")
                    continue
                self.depth_history.append(frame)
        return refreshed

    def _decode_frame(self, parts: list[bytes]) -> DepthFrame:
        arrival_time_ns = time.monotonic_ns()
        if len(parts) == 1:
            payload = parts[0]
            if len(payload) != self._zmq_expected_bytes:
                raise ValueError(f"unexpected legacy frame size {len(payload)}; expected {self._zmq_expected_bytes}")
            width, height = self.zmq_frame_shape
            frame_id = self._zmq_frame_count
            capture_time_ns = arrival_time_ns
            depth_scale = self.zmq_depth_scale
        elif len(parts) == 2:
            header = json.loads(parts[0].decode("utf-8"))
            if int(header["version"]) != DEPTH_PROTOCOL_VERSION:
                raise ValueError(f"unsupported depth protocol version {header['version']}")
            if header.get("dtype") != "uint16":
                raise ValueError(f"unsupported depth dtype {header.get('dtype')!r}")
            width = int(header["width"])
            height = int(header["height"])
            if width <= 0 or height <= 0:
                raise ValueError(f"invalid stream profile {(width, height)}")
            frame_id = int(header["frame_id"])
            capture_time_ns = int(header["capture_time_ns"])
            depth_scale = float(header["depth_scale"])
            if frame_id < 0 or capture_time_ns < 0 or not np.isfinite(depth_scale) or depth_scale <= 0.0:
                raise ValueError("invalid depth frame id, capture time, or scale")
            payload = parts[1]
            expected_bytes = width * height * np.dtype(np.uint16).itemsize
            if len(payload) != expected_bytes:
                raise ValueError(f"payload has {len(payload)} bytes; expected {expected_bytes}")
        else:
            raise ValueError(f"expected one or two message parts, got {len(parts)}")
        depth_m = np.frombuffer(payload, dtype=np.uint16).reshape(height, width).astype(np.float32)
        depth_m *= depth_scale
        return DepthFrame(
            frame_id=frame_id,
            capture_time_ns=capture_time_ns,
            arrival_time_ns=arrival_time_ns,
            depth_m=depth_m,
            clock=header.get("clock", "unknown") if len(parts) == 2 else "monotonic",
        )

    def destroy_node(self):
        """Close the ZMQ socket, then chain up."""
        if self._background_receive:
            self._camera_worker_stop.set()
            self._camera_worker.join()
        else:
            self._close_zmq()
        super().destroy_node()

    def _close_zmq(self):
        if self._zmq_sock is not None:
            self._zmq_sock.close(0)
            self._zmq_sock = None
        if self._history_zmq_sock is not None:
            self._history_zmq_sock.close(0)
            self._history_zmq_sock = None
        if self._zmq_ctx is not None:
            self._zmq_ctx.term()
            self._zmq_ctx = None
