"""Offline tests with local publishers; no RealSense or display is required."""
import json
import os
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import Mock, patch
import uuid

import numpy as np
import zmq

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "astra_tools"), str(ROOT / "zixuan.yang-dev/sensor_hub")]
import rgbd_preview


class RgbdPreviewTests(unittest.TestCase):
    def exercise(self, offset_ns):
        endpoints = ["inproc://" + uuid.uuid4().hex for _ in range(2)]
        done = threading.Event()
        bound = threading.Event()

        def publish():
            context = zmq.Context.instance()
            with context.socket(zmq.PUB) as rgb, context.socket(zmq.PUB) as depth:
                rgb.bind(endpoints[0])
                depth.bind(endpoints[1])
                bound.set()
                frame_id = 0
                while not done.wait(0.01):
                    header = {"version": 1, "width": 2, "height": 1, "frame_id": frame_id,
                              "clock": "unix_time", "capture_time_ns": time.time_ns()}
                    color_header = dict(header, encoding="rgb8", dtype="uint8", channels=3)
                    depth_header = dict(header, dtype="uint16", depth_scale=0.00025, fx=1, fy=1, ppx=0, ppy=0,
                                        capture_time_ns=header["capture_time_ns"] + offset_ns)
                    rgb.send_multipart([json.dumps(color_header).encode(), bytes(6)])
                    depth.send_multipart([json.dumps(depth_header).encode(), bytes(4)])
                    frame_id += 1

        thread = threading.Thread(target=publish, daemon=True)
        thread.start()
        try:
            self.assertTrue(bound.wait(1))
            with patch.object(rgbd_preview, "_TIMEOUT_S", 0.5):
                rgbd_preview.wait_ready(*endpoints, stopped=done)
        finally:
            done.set()
            thread.join(2)
            self.assertFalse(thread.is_alive())

    def test_requires_two_fresh_streams(self):
        self.exercise(0)
        with self.assertRaisesRegex(RuntimeError, "No fresh RealSense depth"):
            self.exercise(-10_000_000_000)

    def test_depth_legend_uses_declared_scale_and_marks_missing(self):
        depth = np.array([[0, 1, 10000, 20000, 30000]], dtype="<u2")
        gray = rgbd_preview._depth_gray(depth, 0.00025)
        np.testing.assert_array_equal(gray, [[0, 255, 128, 1, 1]])

    def test_headless_preview_reports_missing_display(self):
        with patch.dict(os.environ, {"DISPLAY": "", "WAYLAND_DISPLAY": ""}):
            with self.assertRaisesRegex(RuntimeError, "图形桌面"):
                rgbd_preview.require_display()

    def test_q_escape_and_window_close_stop_preview(self):
        rgb = np.array([[[255, 0, 0]]], dtype=np.uint8)
        depth = np.array([[1000]], dtype=np.uint16)
        for key, window in ((ord("q"), 0), (27, 0), (-1, -1)):
            with self.subTest(key=key):
                gui = Mock()
                gui.waitKey.return_value = key
                gui.getWindowProperty.return_value = window
                def frames(*args):
                    yield rgb, depth, 0.001
                    self.fail("Preview tried to display another frame after close")
                with patch.dict(os.environ, {"DISPLAY": ":test"}), patch.dict(sys.modules, {"cv2": gui}), \
                        patch.object(rgbd_preview, "_frames", frames):
                    rgbd_preview.preview("", "", threading.Event())
                self.assertEqual(gui.imshow.call_count, 2)
                self.assertEqual(gui.destroyWindow.call_count, 2)


if __name__ == "__main__":
    unittest.main()
