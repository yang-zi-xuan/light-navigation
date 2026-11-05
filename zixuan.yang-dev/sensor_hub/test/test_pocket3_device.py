"""Exercise control validation and descriptor lifetime without USB hardware."""
import ctypes as C
import errno
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from sensor_hub import pocket3_device as module


class FakeKernel:
    def __init__(self):
        self.driver = b"uvcvideo"
        self.card = b"DJIPocket3: OsmoPocket3"
        self.caps = 0x00000001 | 0x04000000
        self.values = {"pan_absolute": -3960, "tilt_absolute": -12960, "zoom_absolute": 100}
        self.limits = {"pan_absolute": (-126000, 774000, 3600),
                       "tilt_absolute": (-324000, 324000, 3600), "zoom_absolute": (100, 400, 1)}
        self.flags, self.types = {}, {}
        self.missing = set()
        self.reads, self.writes, self.closes, self.opens = [], [], [], []
        self.fail_request = None
        self.driver_adjustment = 0

    def open(self, path, flags):
        self.opens.append((path, flags))
        return 71

    def close(self, fd):
        self.closes.append(fd)

    def ioctl(self, fd, request, buf, mutate):
        assert fd == 71 and mutate is True
        if request == self.fail_request:
            raise OSError(errno.ENODEV, "device disconnected")
        if request == module.VIDIOC_QUERYCAP:
            q = module.Capability.from_buffer(buf)
            q.driver, q.card, q.bus_info = self.driver, self.card, b"usb-1-3"
            q.capabilities, q.device_caps = 0x80000000, self.caps
            return 0
        structure = module.QueryControl if request == module.VIDIOC_QUERYCTRL else module.Control
        q = structure.from_buffer(buf)
        name = {v: k for k, v in module.CONTROL_IDS.items()}[q.id]
        if name in self.missing:
            raise OSError(errno.EINVAL, "unsupported control")
        if request == module.VIDIOC_QUERYCTRL:
            q.name = name.encode()
            q.type = self.types.get(name, 1)
            q.minimum, q.maximum, q.step = self.limits[name]
            q.default_value, q.flags = 0, self.flags.get(name, 0)
        elif request == module.VIDIOC_G_CTRL:
            self.reads.append(name)
            q.value = self.values[name]
        elif request == module.VIDIOC_S_CTRL:
            self.writes.append((name, q.value))
            q.value += self.driver_adjustment
        else:
            raise AssertionError("unexpected ioctl")
        return 0


class TestPocket3Device(unittest.TestCase):
    def setUp(self):
        self.kernel = FakeKernel()
        self.fcntl_patch = patch.object(module, "fcntl", SimpleNamespace(ioctl=self.kernel.ioctl))
        # Replace only this module's os, so pytest/unittest keep their real os.
        self.os_patch = patch.object(module, "os", SimpleNamespace(
            fspath=lambda x: str(x), open=self.kernel.open, close=self.kernel.close,
            O_RDWR=2, O_NONBLOCK=2048, O_CLOEXEC=524288))
        self.fcntl_patch.start()
        self.os_patch.start()
        self.addCleanup(self.fcntl_patch.stop)
        self.addCleanup(self.os_patch.stop)

    def test_linux_abi_matches_target(self):
        self.assertEqual(C.sizeof(module.Capability), 104)
        self.assertEqual(C.sizeof(module.QueryControl), 68)
        self.assertEqual(C.sizeof(module.Control), 8)
        self.assertEqual(module.VIDIOC_QUERYCAP, 0x80685600)
        self.assertEqual(module.VIDIOC_S_CTRL, 0xC008561C)

    def test_identity_and_capture_validation_release_wrong_endpoint(self):
        for driver, card, caps in [(b"uvcvideo", b"Intel RealSense 435i", 1),
                                   (b"other", b"Osmo Pocket 3", 1),
                                   (b"uvcvideo", b"DJIPocket3", 0x00800000)]:
            with self.subTest(driver=driver, card=card, caps=caps):
                self.kernel.driver, self.kernel.card, self.kernel.caps = driver, card, caps
                camera = module.Pocket3Device("/dev/not-pocket")
                closed_before = len(self.kernel.closes)
                with self.assertRaisesRegex(ValueError, "/dev/not-pocket"):
                    camera.open()
                self.assertFalse(camera.is_open)
                self.assertEqual(len(self.kernel.closes), closed_before + 1)
        self.assertEqual(self.kernel.writes, [])

    def test_context_lifetime_and_idempotent_open_close(self):
        camera = module.Pocket3Device("/dev/pocket")
        self.assertEqual(self.kernel.opens, [])
        self.assertFalse(camera.is_open)
        with camera as opened:
            self.assertIs(opened, camera)
            self.assertIs(camera.open(), camera)
            self.assertEqual(camera.capability["card"], "DJIPocket3: OsmoPocket3")
        camera.close()
        self.assertEqual(len(self.kernel.opens), 1)
        self.assertEqual(self.kernel.closes, [71])
        with self.assertRaisesRegex(RuntimeError, "closed"):
            camera.read_controls()

    def test_feedback_is_read_fresh_and_not_quantized_to_set_step(self):
        with module.Pocket3Device("/dev/pocket") as camera:
            self.assertEqual(camera.read_controls()["pan_absolute"], -3960)
            self.kernel.values["pan_absolute"] = -4320
            self.assertEqual(camera.read_controls()["pan_absolute"], -4320)
            self.assertEqual(self.kernel.reads.count("pan_absolute") == 2, True)
            controls = camera.describe_controls()
            self.assertEqual(controls["zoom_absolute"]["maximum"], 400)
            self.assertEqual(controls["pan_absolute"]["step"], 3600)
        self.assertEqual(self.kernel.writes, [])

    def test_step_quantization_and_driver_target_are_distinct_from_feedback(self):
        self.kernel.driver_adjustment = 1
        with module.Pocket3Device("/dev/pocket") as camera:
            self.assertEqual(camera.normalize_control("pan_absolute", -3960), -3600)
            self.assertEqual(camera.normalize_control("pan_absolute", 1800), 3600)
            self.assertEqual(self.kernel.writes, [])
            self.assertEqual(camera.set_control("pan_absolute", -3960), -3599)
            self.assertEqual(self.kernel.writes, [("pan_absolute", -3600)])
            self.assertEqual(camera.get_control("pan_absolute"), -3960)

    def test_bad_values_never_issue_writes(self):
        with module.Pocket3Device("/dev/pocket") as camera:
            for value in [None, True, "100", 100.0, float("nan"), 2**40, 99, 401]:
                with self.subTest(value=value):
                    with self.assertRaisesRegex(ValueError, "/dev/pocket"):
                        camera.set_control("zoom_absolute", value)
        self.assertEqual(self.kernel.writes, [])

    def test_current_native_write_flags_are_obeyed(self):
        with module.Pocket3Device("/dev/pocket") as camera:
            for flag in [1, 2, 4, 16]:
                with self.subTest(flag=flag):
                    self.kernel.flags["zoom_absolute"] = 0
                    self.assertEqual(camera.normalize_control("zoom_absolute", 120), 120)
                    self.kernel.flags["zoom_absolute"] = flag
                    with self.assertRaisesRegex(ValueError, "not a writable integer"):
                        camera.set_control("zoom_absolute", 120)
        self.assertEqual(self.kernel.writes, [])

    def test_invalid_native_limits_prevent_writes(self):
        with module.Pocket3Device("/dev/pocket") as camera:
            for limits in [(100, 400, 0), (400, 100, 1)]:
                with self.subTest(limits=limits):
                    self.kernel.limits["zoom_absolute"] = limits
                    with self.assertRaisesRegex(ValueError, "invalid native limits"):
                        camera.set_control("zoom_absolute", 120)
        self.assertEqual(self.kernel.writes, [])

    def test_unknown_or_non_integer_controls_prevent_writes(self):
        with module.Pocket3Device("/dev/pocket") as camera:
            for name in ["roll_absolute", None, []]:
                with self.subTest(name=name):
                    with self.assertRaisesRegex(ValueError, "unsupported control"):
                        camera.set_control(name, 0)
            self.kernel.types["zoom_absolute"] = 4
            with self.assertRaisesRegex(ValueError, "not a writable integer"):
                camera.set_control("zoom_absolute", 120)
        self.assertEqual(self.kernel.writes, [])

    def test_unavailable_controls_are_explicitly_absent_from_feedback(self):
        self.kernel.missing.add("pan_absolute")
        self.kernel.flags["tilt_absolute"] = 1
        with module.Pocket3Device("/dev/pocket") as camera:
            controls = camera.describe_controls()
            self.assertNotIn("pan_absolute", controls)
            self.assertIsNone(controls["tilt_absolute"]["value"])
            self.assertEqual(camera.read_controls(), {"zoom_absolute": 100})
        self.assertEqual(self.kernel.reads, ["zoom_absolute", "zoom_absolute"])

    def test_inactive_and_write_only_are_not_published_as_valid_feedback(self):
        self.kernel.flags["pan_absolute"] = 16
        self.kernel.flags["tilt_absolute"] = 64
        with module.Pocket3Device("/dev/pocket") as camera:
            self.assertEqual(camera.read_controls(), {"zoom_absolute": 100})
        self.assertEqual(self.kernel.reads, ["zoom_absolute"])

    def test_feedback_read_only_control_remains_readable(self):
        self.kernel.flags["pan_absolute"] = 4
        with module.Pocket3Device("/dev/pocket") as camera:
            self.assertEqual(camera.get_control("pan_absolute"), -3960)
            with self.assertRaisesRegex(ValueError, "not a writable integer"):
                camera.set_control("pan_absolute", 0)

    def test_disconnect_error_keeps_errno_and_device_context(self):
        with module.Pocket3Device("/dev/pocket") as camera:
            self.kernel.fail_request = module.VIDIOC_G_CTRL
            with self.assertRaisesRegex(OSError, "/dev/pocket.*G_CTRL") as caught:
                camera.read_controls()
            self.assertEqual(caught.exception.errno, errno.ENODEV)
        self.assertEqual(self.kernel.closes, [71])

    def test_query_failure_also_releases_descriptor(self):
        self.kernel.fail_request = module.VIDIOC_QUERYCAP
        camera = module.Pocket3Device("/dev/pocket")
        with self.assertRaisesRegex(OSError, "QUERYCAP"):
            camera.open()
        self.assertFalse(camera.is_open)
        self.assertEqual(self.kernel.closes, [71])

    def test_permission_error_keeps_device_context(self):
        def denied(*unused):
            raise PermissionError(errno.EACCES, "permission denied")
        module.os.open = denied
        camera = module.Pocket3Device("/dev/pocket")
        with self.assertRaisesRegex(OSError, "/dev/pocket.*cannot open controls") as caught:
            camera.open()
        self.assertEqual(caught.exception.errno, errno.EACCES)
        self.assertFalse(camera.is_open)


if __name__ == "__main__":
    unittest.main()
