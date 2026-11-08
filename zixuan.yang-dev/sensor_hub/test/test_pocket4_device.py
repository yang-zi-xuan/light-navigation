"""Pocket 4 device discovery, control quantization and view math, without hardware."""
import errno
import math
import unittest
from unittest.mock import patch

import numpy as np

from sensor_hub import pocket4_device as device
from sensor_hub.pocket4_view import ViewCalibration, clamp, digital_zoom


class FakeKernel:
    """QUERYCAP/QUERYCTRL/G_CTRL/S_CTRL answers of a webcam-mode Pocket 4."""

    def __init__(self, card=b"OsmoPocket4-ANGVP8F0020W3G"):
        self.card = card
        self.values = {"pan_absolute": 0, "tilt_absolute": -36000, "zoom_absolute": 100}
        self.limits = {"pan_absolute": (-126000, 774000, 3600),
                       "tilt_absolute": (-324000, 324000, 3600), "zoom_absolute": (100, 400, 1)}
        self.missing = set()
        self.writes = []

    def open(self, path, flags):
        return 71

    def close(self, fd):
        pass

    def ioctl(self, fd, request, buf, mutate):
        if request == device.VIDIOC_QUERYCAP:
            q = device.Capability.from_buffer(buf)
            q.driver, q.card, q.bus_info = b"uvcvideo", self.card, b"usb-1-3"
            q.capabilities, q.device_caps = 0x80000000, 0x00000001 | 0x04000000
            return 0
        if request == device.VIDIOC_QUERYCTRL:
            q = device.QueryControl.from_buffer(buf)
            name = next(k for k, v in device.CONTROL_IDS.items() if v == q.id)
            if name in self.missing:
                raise OSError(errno.EINVAL, "no such control")
            q.type, (q.minimum, q.maximum, q.step), q.flags = 1, self.limits[name], 0
            return 0
        control = device.Control.from_buffer(buf)
        name = next(k for k, v in device.CONTROL_IDS.items() if v == control.id)
        if request == device.VIDIOC_G_CTRL:
            control.value = self.values[name]
        elif request == device.VIDIOC_S_CTRL:
            self.writes.append((name, control.value))
            self.values[name] = control.value
        return 0


class Pocket4DeviceTests(unittest.TestCase):
    def test_card_name_identifies_the_pocket4_and_rejects_the_pocket3(self):
        self.assertTrue(device.is_pocket4_card("uvcvideo", "OsmoPocket4-ANGVP8F0020W3G"))
        self.assertTrue(device.is_pocket4_card("uvcvideo", "DJI Osmo Pocket 4"))
        self.assertFalse(device.is_pocket4_card("uvcvideo", "DJIPocket3: OsmoPocket3"))
        self.assertFalse(device.is_pocket4_card("other", "OsmoPocket4"))

    def test_open_describes_controls_and_quantizes_writes(self):
        kernel = FakeKernel()
        with patch.object(device.os, "open", kernel.open), patch.object(device.os, "close", kernel.close), \
                patch.object(device.fcntl, "ioctl", kernel.ioctl):
            with device.Pocket4Device("/dev/video9") as camera:
                controls = camera.describe_controls()
                self.assertEqual(controls["tilt_absolute"]["value"], -36000)
                self.assertTrue(controls["pan_absolute"]["writable"])
                self.assertEqual(camera.set_control("pan_absolute", 37000), 36000)
                with self.assertRaises(ValueError):
                    camera.set_control("pan_absolute", 900000)
            kernel.missing = {"zoom_absolute"}
            with device.Pocket4Device("/dev/video9") as camera:
                self.assertNotIn("zoom_absolute", camera.describe_controls())

    def test_open_refuses_a_pocket3(self):
        kernel = FakeKernel(card=b"DJIPocket3: OsmoPocket3")
        with patch.object(device.os, "open", kernel.open), patch.object(device.os, "close", kernel.close), \
                patch.object(device.fcntl, "ioctl", kernel.ioctl):
            with self.assertRaises(ValueError):
                device.Pocket4Device("/dev/video9").open()

    def test_discovery_prefers_by_id_and_skips_other_cameras(self):
        cards = {"/dev/v4l/by-id/usb-DJI_OsmoPocket4-X_1-video-index0": ("uvcvideo", "OsmoPocket4-X", 1),
                 "/dev/video0": ("uvcvideo", "Intel(R) RealSense(TM) Depth Ca", 1),
                 "/dev/video6": ("uvcvideo", "OsmoPocket4-X", 1)}
        def describe(path):
            driver, card, caps = cards[path]
            return {"driver": driver, "card": card, "effective_caps": caps}
        with patch.object(device, "describe_video_node", describe):
            with patch.object(device.glob, "glob", lambda pattern: [p for p in cards if (
                    "by-id" in pattern) == ("by-id" in p)]):
                self.assertEqual(device.find_pocket4_device(), "/dev/v4l/by-id/usb-DJI_OsmoPocket4-X_1-video-index0")
            with patch.object(device.glob, "glob", lambda pattern: [] if "by-id" in pattern else ["/dev/video0", "/dev/video6"]):
                self.assertEqual(device.find_pocket4_device(), "/dev/video6")
            with patch.object(device.glob, "glob", lambda pattern: [] if "by-id" in pattern else ["/dev/video0"]):
                self.assertIsNone(device.find_pocket4_device())

    def test_quantize_rounds_to_steps_inside_the_range(self):
        self.assertEqual(device.quantize(5, 0, 10, 4), 4)
        self.assertEqual(device.quantize(6, 0, 10, 4), 8)
        self.assertEqual(device.quantize(10, 0, 10, 4), 8)
        with self.assertRaises(ValueError):
            device.quantize(11, 0, 10, 4)


class Pocket4ViewTests(unittest.TestCase):
    def test_robot_facing_angles_follow_sign_and_zero(self):
        plain = ViewCalibration()
        self.assertEqual(plain.angle("pan", 36000), -10.0, "device right is robot-facing negative")
        self.assertEqual(plain.angle("tilt", 36000), 10.0)
        self.assertEqual(plain.raw("tilt", -10.0), -36000)
        flipped = ViewCalibration(pan_sign=-1.0, pan_zero_deg=5.0)
        self.assertAlmostEqual(flipped.angle("pan", 5 * 3600), 0.0)
        self.assertAlmostEqual(flipped.angle("pan", 15 * 3600), -10.0)
        self.assertEqual(flipped.raw("pan", -10.0), 15 * 3600)
        self.assertEqual(flipped.angle_range("pan", -126000, 774000), (-210.0, 40.0))
        with self.assertRaises(ValueError):
            ViewCalibration(pan_sign=2.0).validate()

    def test_field_of_view_narrows_with_zoom(self):
        cal = ViewCalibration(hfov_deg=80.0)
        self.assertAlmostEqual(cal.hfov_at(1.0), 80.0)
        self.assertAlmostEqual(cal.hfov_at(2.0), math.degrees(2 * math.atan(math.tan(math.radians(40)) / 2)))
        self.assertAlmostEqual(cal.hfov_at(0.5), 80.0)

    def test_digital_zoom_crops_the_centre_and_keeps_the_size(self):
        frame = np.zeros((360, 640, 3), np.uint8)
        frame[170:190, 310:330] = 255
        self.assertIs(digital_zoom(frame, 1.0), frame)
        zoomed = digital_zoom(frame, 2.0)
        self.assertEqual(zoomed.shape, frame.shape)
        self.assertGreater(int((zoomed > 0).sum()), int((frame > 0).sum()) * 3)

    def test_clamp_reports_whether_it_changed_the_value(self):
        self.assertEqual(clamp(5.0, 0.0, 3.0), (3.0, True))
        self.assertEqual(clamp(2.0, 0.0, 3.0), (2.0, False))


if __name__ == "__main__":
    unittest.main()
