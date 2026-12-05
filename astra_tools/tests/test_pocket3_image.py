import base64
import threading
import time
import unittest
from types import SimpleNamespace

import numpy as np

from agent_harness.ros_subscribers import RosSensorNode

try:
    import cv2
except ImportError:
    cv2 = None


class ImageBuffer:
    """Exercise production ROS callbacks and caches without starting a ROS node."""

    def __init__(self):
        self._lock = threading.Lock()
        self._phone_jpeg = None
        self._phone_hd_jpeg = None
        self._pocket3_jpeg = None
        self._pocket3_hd_jpeg = None
        self._sensors = {key: None for key in (
            "phone_image", "phone_image_hd", "pocket3_image", "pocket3_image_hd")}
        self.phone_topic = "/sensors/phone/image_raw"
        self.phone_image_hd_topic = "/sensors/phone/image_hd_raw"
        self.phone_freshness_ms = 2500.0
        self.phone_image_hd_freshness_ms = 2500.0
        self.phone_image_hd_max_width = 0
        self.phone_image_hd_jpeg_quality = 95
        self.color_max_width = 640
        self.color_jpeg_quality = 80
        self.pocket3_image_topic = "/sensors/pocket3/image_low_raw"
        self.pocket3_image_hd_topic = "/sensors/pocket3/image_hd_raw"
        self.pocket3_image_max_width = 0
        self.pocket3_image_hd_max_width = 0
        self.pocket3_image_jpeg_quality = 90
        self.pocket3_image_hd_jpeg_quality = 95
        self.pocket3_image_freshness_ms = 2500.0
        self.pocket3_image_hd_freshness_ms = 2500.0
        self._rgb = None
        self.phone_gps_topic = "/sensors/phone/gps/fix"
        self.phone_gps_freshness_ms = 5000.0

    def __getattr__(self, name):
        # Bind helpers too, so callbacks use their real timestamp/freshness implementation.
        method = getattr(RosSensorNode, name)
        return method.__get__(self, type(self))


@unittest.skipIf(cv2 is None, "OpenCV JPEG codec is not installed")
class Pocket3ImageTests(unittest.TestCase):
    def setUp(self):
        self.buffer = ImageBuffer()

    def image(self, width=640, height=360, color=(20, 80, 220), stamp_ns=None, padding=0,
              frame_id="pocket3_optical_frame"):
        if stamp_ns is None:
            stamp_ns = time.time_ns()
        pixels = np.empty((height, width, 3), dtype=np.uint8)
        pixels[:] = color
        rows = np.full((height, width * 3 + padding), 253, dtype=np.uint8)
        rows[:, :width * 3] = pixels.reshape(height, width * 3)
        return SimpleNamespace(
            width=width, height=height, encoding="bgr8", step=width * 3 + padding, data=rows.tobytes(),
            header=SimpleNamespace(frame_id=frame_id,
                                   stamp=SimpleNamespace(sec=stamp_ns // 1000000000,
                                                         nanosec=stamp_ns % 1000000000)))

    def decode(self, frame):
        self.assertTrue(frame["ok"], frame)
        self.assertTrue(frame["available"])
        self.assertTrue(frame["fresh"])
        self.assertEqual(frame["mime_type"], "image/jpeg")
        encoded = np.frombuffer(base64.b64decode(frame["jpeg_base64"]), dtype=np.uint8)
        decoded = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
        self.assertIsNotNone(decoded)
        return decoded

    def assert_color(self, image, color):
        pixel = image[image.shape[0] // 2, image.shape[1] // 2].astype(int)
        self.assertLessEqual(int(np.max(np.abs(pixel - np.asarray(color)))), 6)

    def test_native_resolution_bgr_header_and_timestamps_are_preserved_for_both_streams(self):
        for callback, getter, key, width, height, color in (
            ("_pocket3_cb", "pocket3_frame", "pocket3_image", 640, 360, (20, 80, 220)),
            ("_pocket3_hd_cb", "pocket3_hd_frame", "pocket3_image_hd", 1280, 720, (180, 40, 10)),
        ):
            with self.subTest(stream=key):
                msg = self.image(width, height, color)
                getattr(self.buffer, callback)(msg)
                frame = getattr(self.buffer, getter)()
                decoded = self.decode(frame)
                self.assertEqual(decoded.shape, (height, width, 3))
                self.assert_color(decoded, color)
                self.assertEqual((frame["width"], frame["height"]), (width, height))
                self.assertEqual((frame["jpeg_width"], frame["jpeg_height"]), (width, height))
                self.assertEqual(frame["sensor"], key)
                self.assertEqual(frame["topic"], getattr(self.buffer, key + "_topic"))
                self.assertEqual(frame["encoding"], "bgr8")
                self.assertEqual(frame["frame_id"], msg.header.frame_id)
                self.assertEqual(frame["stamp_ns"], msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec)
                self.assertEqual(frame["header"], {
                    "frame_id": msg.header.frame_id,
                    "stamp": {"sec": msg.header.stamp.sec, "nanosec": msg.header.stamp.nanosec},
                })
                self.assertTrue(frame["timestamp_valid"])
                self.assertGreater(frame["receive_time_ns"], 0)
                self.assertGreaterEqual(frame["age_ms"], 0)
                self.assertGreaterEqual(frame["source_age_ms"], 0)
                self.assertEqual(frame["freshness_limit_ms"], 2500.0)

    def test_ros_row_padding_is_not_encoded_as_pixels(self):
        msg = self.image(width=640, height=360, color=(35, 140, 65), padding=17)
        self.buffer._pocket3_cb(msg)
        decoded = self.decode(self.buffer.pocket3_frame())
        self.assertEqual(decoded.shape, (360, 640, 3))
        self.assert_color(decoded, (35, 140, 65))
        self.assertLessEqual(int(np.max(np.abs(decoded[:, -1].astype(int) - (35, 140, 65)))), 6)

    def test_low_hd_and_phone_caches_never_supply_each_others_image(self):
        self.buffer._phone_cb(self.image(color=(10, 200, 40), frame_id="phone_optical_frame"))
        self.buffer._phone_hd_cb(self.image(1280, 720, (90, 30, 190), frame_id="phone_optical_frame"))
        for getter in (self.buffer.pocket3_frame, self.buffer.pocket3_hd_frame):
            frame = getter()
            self.assertFalse(frame["ok"])
            self.assertFalse(frame["available"])
            self.assertNotIn("jpeg_base64", frame)
        self.buffer._pocket3_cb(self.image(color=(20, 80, 220)))
        self.assertFalse(self.buffer.pocket3_hd_frame()["ok"])
        self.assertNotIn("jpeg_base64", self.buffer.pocket3_hd_frame())
        self.buffer._pocket3_hd_cb(self.image(1280, 720, (180, 40, 10)))
        self.assert_color(self.decode(self.buffer.pocket3_frame()), (20, 80, 220))
        self.assert_color(self.decode(self.buffer.pocket3_hd_frame()), (180, 40, 10))
        phone = self.buffer.phone_frame()
        phone_hd = self.buffer.phone_hd_frame()
        self.assertEqual(phone["frame_id"], "phone_optical_frame")
        self.assertEqual(phone_hd["frame_id"], "phone_optical_frame")
        self.assert_color(cv2.imdecode(np.frombuffer(base64.b64decode(phone["jpeg_base64"]), np.uint8), 1), (10, 200, 40))
        self.assert_color(cv2.imdecode(np.frombuffer(base64.b64decode(phone_hd["jpeg_base64"]), np.uint8), 1), (90, 30, 190))
        hd_only = ImageBuffer()
        hd_only._pocket3_hd_cb(self.image(1280, 720))
        self.assertFalse(hd_only.pocket3_frame()["ok"])
        self.assertNotIn("jpeg_base64", hd_only.pocket3_frame())

    def test_receive_age_expiration_is_independent_and_never_falls_back_to_other_stream(self):
        self.buffer._pocket3_cb(self.image())
        self.buffer._pocket3_hd_cb(self.image(1280, 720))
        self.buffer._sensors["pocket3_image"]["receive_time_ns"] -= 3000000000
        low = self.buffer.pocket3_frame()
        self.assertFalse(low["ok"])
        self.assertFalse(low["fresh"])
        self.assertNotIn("jpeg_base64", low)
        self.assertEqual(low["topic"], self.buffer.pocket3_image_topic)
        self.assertTrue(self.buffer.pocket3_hd_frame()["ok"])
        self.buffer._pocket3_cb(self.image())
        self.buffer._sensors["pocket3_image_hd"]["receive_time_ns"] -= 3000000000
        hd = self.buffer.pocket3_hd_frame()
        self.assertFalse(hd["ok"])
        self.assertNotIn("jpeg_base64", hd)
        self.assertTrue(self.buffer.pocket3_frame()["ok"])

    def test_old_source_timestamp_is_rejected_even_when_received_just_now(self):
        for callback, getter in (("_pocket3_cb", "pocket3_frame"), ("_pocket3_hd_cb", "pocket3_hd_frame")):
            with self.subTest(stream=getter):
                getattr(self.buffer, callback)(self.image(stamp_ns=time.time_ns() - 30000000000))
                frame = getattr(self.buffer, getter)()
                self.assertFalse(frame["ok"])
                self.assertFalse(frame["fresh"])
                self.assertGreater(frame["source_age_ms"], 2500.0)
                self.assertLess(frame["age_ms"], 2500.0)
                self.assertNotIn("jpeg_base64", frame)

    def test_missing_or_future_source_timestamp_is_rejected(self):
        for callback, getter in (("_pocket3_cb", "pocket3_frame"), ("_pocket3_hd_cb", "pocket3_hd_frame")):
            for stamp in (0, time.time_ns() + 10000000000):
                with self.subTest(stream=getter, stamp=stamp):
                    getattr(self.buffer, callback)(self.image(stamp_ns=stamp))
                    frame = getattr(self.buffer, getter)()
                    self.assertFalse(frame["ok"])
                    self.assertFalse(frame["fresh"])
                    self.assertFalse(frame["timestamp_valid"])
                    self.assertNotIn("jpeg_base64", frame)

    def test_corrupt_new_frame_clears_only_its_own_cache_and_returns_status(self):
        self.buffer._pocket3_cb(self.image())
        self.buffer._pocket3_hd_cb(self.image(1280, 720))
        invalid = self.image()
        invalid.data = invalid.data[:10]
        self.buffer._pocket3_cb(invalid)
        frame = self.buffer.pocket3_frame()
        self.assertFalse(frame["ok"])
        self.assertIn("error", frame)
        self.assertNotIn("jpeg_base64", frame)
        self.assertIsNone(self.buffer._pocket3_jpeg)
        self.assertTrue(self.buffer.pocket3_hd_frame()["ok"])

    def test_explicit_resize_override_does_not_change_source_dimensions(self):
        self.buffer.pocket3_image_hd_max_width = 640
        self.buffer._pocket3_hd_cb(self.image(1280, 720))
        frame = self.buffer.pocket3_hd_frame()
        decoded = self.decode(frame)
        self.assertEqual(decoded.shape, (360, 640, 3))
        self.assertEqual((frame["width"], frame["height"]), (1280, 720))
        self.assertEqual((frame["jpeg_width"], frame["jpeg_height"]), (640, 360))

    def test_snapshot_reports_separate_freshness_without_including_either_jpeg(self):
        self.buffer._pocket3_cb(self.image(stamp_ns=time.time_ns() - 30000000000))
        self.buffer._pocket3_hd_cb(self.image(1280, 720))
        sensors = self.buffer.snapshot()["sensors"]
        self.assertFalse(sensors["pocket3_image"]["fresh"])
        self.assertTrue(sensors["pocket3_image_hd"]["fresh"])
        self.assertGreater(sensors["pocket3_image"]["source_age_ms"], 2500.0)
        for key in ("pocket3_image", "pocket3_image_hd"):
            frame = sensors[key]
            self.assertIn("header", frame)
            self.assertIn("receive_time_ns", frame)
            self.assertNotIn("jpeg_base64", frame)
            self.assertEqual(frame["fresh"], getattr(self.buffer, "pocket3_hd_frame" if key.endswith("_hd") else "pocket3_frame")()["fresh"])


if __name__ == "__main__":
    unittest.main()
