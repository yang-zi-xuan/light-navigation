import base64
import threading
import unittest
from types import SimpleNamespace

import numpy as np
from agent_harness.ros_subscribers import RosSensorNode

try:
    import cv2
except ImportError:
    cv2 = None


class ImageBuffer:
    """Exercise production image callbacks without creating any ROS publishers."""
    _store_image = RosSensorNode._store_image
    _image_frame = RosSensorNode._image_frame
    _phone_cb = RosSensorNode._phone_cb
    _phone_hd_cb = RosSensorNode._phone_hd_cb
    phone_frame = RosSensorNode.phone_frame
    phone_hd_frame = RosSensorNode.phone_hd_frame

    def __init__(self):
        self._lock = threading.Lock()
        self._phone_jpeg = self._phone_hd_jpeg = None
        self._sensors = {"phone_image": None, "phone_image_hd": None}
        self.phone_topic = "/sensors/phone/image_raw"
        self.phone_image_hd_topic = "/sensors/phone/image_hd_raw"
        self.color_max_width = 640
        self.color_jpeg_quality = 80
        self.phone_freshness_ms = self.phone_image_hd_freshness_ms = 2500.0
        self.phone_image_hd_max_width = 0
        self.phone_image_hd_jpeg_quality = 95


@unittest.skipIf(cv2 is None, "Run image codec tests in the ROS Python environment with OpenCV")
class PhoneHdImageTests(unittest.TestCase):
    def setUp(self):
        self.buffer = ImageBuffer()
        image = np.zeros((720, 1280, 3), dtype=np.uint8)
        image[:, :640] = (20, 80, 220)
        image[:, 640:] = (180, 40, 10)
        self.msg = SimpleNamespace(
            width=1280, height=720, encoding="bgr8", step=3840, data=image.tobytes(),
            header=SimpleNamespace(frame_id="phone_camera_optical_frame", stamp=SimpleNamespace(sec=42, nanosec=7)),
        )

    def decode(self, frame):
        payload = np.frombuffer(base64.b64decode(frame["jpeg_base64"]), dtype=np.uint8)
        return cv2.imdecode(payload, cv2.IMREAD_COLOR)

    def test_hd_keeps_native_resolution_and_old_camera_keeps_its_resize(self):
        self.buffer._phone_cb(self.msg)
        self.buffer._phone_hd_cb(self.msg)
        ordinary, hd = self.buffer.phone_frame(), self.buffer.phone_hd_frame()
        self.assertTrue(ordinary["ok"] and hd["ok"])
        self.assertEqual(self.decode(ordinary).shape, (360, 640, 3))
        decoded = self.decode(hd)
        self.assertEqual(decoded.shape, (720, 1280, 3))
        self.assertLess(np.max(np.abs(decoded[100, 100].astype(int) - [20, 80, 220])), 6)
        self.assertEqual((hd["jpeg_width"], hd["jpeg_height"]), (1280, 720))
        self.assertEqual(hd["stamp_ns"], ordinary["stamp_ns"])
        self.assertEqual(hd["topic"], "/sensors/phone/image_hd_raw")

    def test_absent_and_stale_hd_do_not_replace_the_ordinary_image(self):
        self.buffer._phone_cb(self.msg)
        self.assertFalse(self.buffer.phone_hd_frame()["ok"])
        self.buffer._phone_hd_cb(self.msg)
        self.buffer._sensors["phone_image_hd"]["receive_time_ns"] -= 3_000_000_000
        hd = self.buffer.phone_hd_frame()
        self.assertFalse(hd["ok"])
        self.assertNotIn("jpeg_base64", hd)
        self.assertTrue(self.buffer.phone_frame()["ok"])

    def test_bad_source_frame_reports_error_without_an_image(self):
        self.msg.data = b"bad-buffer"
        self.buffer._phone_hd_cb(self.msg)
        hd = self.buffer.phone_hd_frame()
        self.assertFalse(hd["ok"])
        self.assertIn("shorter", hd["error"])
        self.assertNotIn("jpeg_base64", hd)


if __name__ == "__main__":
    unittest.main()
