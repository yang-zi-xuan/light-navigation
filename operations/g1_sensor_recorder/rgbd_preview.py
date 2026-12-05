"""Read the shared D435 RGB and full-resolution, metric depth streams."""
from contextlib import ExitStack, closing
import os
import time

import numpy as np
import zmq

from agent_harness.realsense_color import parse_rgb_packet
from sensor_hub.depth_stream import decode_depth_packet, StaleDepthCaptureError, validate_depth_capture


_FRESH_S = 1.0
_TIMEOUT_S = 4.0


def _frames(color_address, depth_address, stopped):
    streams = (("RGB", color_address, parse_rgb_packet), ("depth", depth_address, decode_depth_packet))
    context = zmq.Context.instance()
    poller = zmq.Poller()
    latest = {}
    received = {}
    started = time.monotonic()
    with ExitStack() as sockets:
        inputs = {}
        for name, address, decode in streams:
            sock = sockets.enter_context(context.socket(zmq.SUB))
            sock.setsockopt(zmq.LINGER, 0)
            sock.setsockopt(zmq.RCVHWM, 2)
            sock.setsockopt(zmq.SUBSCRIBE, b"")
            sock.connect(address)
            poller.register(sock, zmq.POLLIN)
            inputs[sock] = name, decode
        while not stopped.is_set():
            changed = False
            for sock, events in poller.poll(50):
                if not events & zmq.POLLIN:
                    continue
                name, decode = inputs[sock]
                parts = sock.recv_multipart()
                try:
                    metadata, pixels = decode(parts)
                    previous = latest[name][0] if name in latest else {}
                    validate_depth_capture(metadata, now_ns=time.time_ns(), max_age_sec=_FRESH_S,
                                           future_tolerance_sec=0.25,
                                           last_capture_time_ns=previous.get("capture_time_ns"),
                                           last_frame_id=previous.get("frame_id"))
                except StaleDepthCaptureError:
                    continue
                except (KeyError, TypeError, ValueError) as error:
                    raise RuntimeError("Invalid RealSense %s frame: %s" % (name, error)) from error
                latest[name] = metadata, pixels
                received[name] = time.monotonic()
                changed = True

            now = time.monotonic()
            missing = [name for name, _, _ in streams if now - received.get(name, started) > _TIMEOUT_S]
            if missing:
                raise RuntimeError("No fresh RealSense %s frames for %.0f seconds" % (" and ".join(missing), _TIMEOUT_S))
            if changed and len(latest) == 2:
                oldest_ns = min(frame[0]["capture_time_ns"] for frame in latest.values())
                if time.time_ns() - oldest_ns <= _FRESH_S * 1e9:
                    depth_header, depth = latest["depth"]
                    yield latest["RGB"][1], depth, depth_header["depth_scale"]


def wait_ready(color_address, depth_address, stopped):
    """Wait for both fresh streams, then release the two subscriber sockets."""
    with closing(_frames(color_address, depth_address, stopped)) as frames:
        next(frames, None)


def _depth_gray(depth, scale):
    distance = np.minimum(depth.astype(np.float32) * scale, 5.0)
    gray = (1 + np.rint(254 * (1 - distance / 5.0))).astype(np.uint8)
    gray[depth == 0] = 0
    return gray


def require_display():
    if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
        raise RuntimeError("实时预览需要图形桌面。仅启动采集时，请省略 --preview。")


def preview(color_address, depth_address, stopped):
    """Show the latest images in independent windows, preserving their pixel dimensions."""
    import cv2

    names = ("RealSense RGB", "RealSense depth | near: white | 5m+: dark | invalid: black")
    windows = []
    try:
        with closing(_frames(color_address, depth_address, stopped)) as frames:
            for rgb, depth, scale in frames:
                if not windows:
                    for name in names:
                        cv2.namedWindow(name, cv2.WINDOW_AUTOSIZE)
                        windows.append(name)
                    cv2.moveWindow(names[0], 0, 32)
                    cv2.moveWindow(names[1], rgb.shape[1] + 16, 32)
                cv2.imshow(names[0], cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                cv2.imshow(names[1], _depth_gray(depth, scale))
                if (cv2.waitKey(1) & 0xff) in (ord("q"), ord("Q"), 27):
                    break
                try:
                    # FULLSCREEN is available on GTK versions that lack WND_PROP_VISIBLE.
                    if any(cv2.getWindowProperty(name, cv2.WND_PROP_FULLSCREEN) < 0 for name in windows):
                        break
                except cv2.error:
                    break  # Some backends raise when the user has closed the window.
    finally:
        for name in windows:
            try:
                cv2.destroyWindow(name)
            except cv2.error:
                pass
