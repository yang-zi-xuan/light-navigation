"""Check startup diagnostics without ZMQ, camera hardware, or child processes."""

import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

SCRIPT = Path(__file__).with_name("camera_control.py")
SPEC = importlib.util.spec_from_file_location("camera_control_under_test", SCRIPT)
camera_control = importlib.util.module_from_spec(SPEC)
with patch.dict(sys.modules, {"zmq": SimpleNamespace()}):
    SPEC.loader.exec_module(camera_control)


class CameraLogTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.log = self.root / "camera.log"
        paths = patch.multiple(camera_control, ROOT=self.root, LOG_FILE=self.log, LOCK_FILE=self.root / "camera.lock")
        paths.start()
        self.addCleanup(paths.stop)

    def test_missing_log_is_empty(self):
        self.assertEqual(camera_control._log_tail(), "")
        self.assertEqual(camera_control._log_tail(100), "")

    def test_default_keeps_existing_diagnostics(self):
        self.log.write_bytes(b"previous startup\ncurrent startup\n")
        self.assertEqual(camera_control._log_tail(), self.log.read_text())

    def test_offset_keeps_only_current_startup_without_erasing_history(self):
        old = "previous startup: 相机\n".encode()
        current = "current startup: 深度\n".encode()
        self.log.write_bytes(old + current)
        self.assertEqual(camera_control._log_tail(len(old)), current.decode("utf-8"))
        self.assertEqual(self.log.read_bytes(), old + current)

    def test_tail_stays_limited_to_six_thousand_bytes(self):
        old = b"old startup\n"
        current = b"x" * 7000 + b"current failure\n"
        self.log.write_bytes(old + current)
        expected = current[-6000:].decode("utf-8")
        self.assertEqual(camera_control._log_tail(), expected)
        self.assertEqual(camera_control._log_tail(len(old)), expected)

    def test_no_new_output_does_not_reuse_previous_errors(self):
        old = b"old startup failed\n"
        self.log.write_bytes(old)
        self.assertEqual(camera_control._log_tail(len(old)), "")

    def test_startup_failure_and_timeout_report_only_current_attempt(self):
        old = b"old video service failure\n"
        current = b"current profile failure\n"

        def launch(*args, **kwargs):
            kwargs["stdout"].write(current)
            return SimpleNamespace(pid=1234)

        for error, clock in ((RuntimeError, [0, 1]), (TimeoutError, [0, 16])):
            with self.subTest(error=error.__name__):
                self.log.write_bytes(old)
                with patch.multiple(
                    camera_control,
                    _status=Mock(return_value=None),
                    _saved_pid=Mock(return_value=None),
                    _save_pid=Mock(),
                    _alive=Mock(return_value=False),
                    _wait_stopped=Mock(),
                    _capture_launch=Mock(return_value=(self.root, ["unused"], {})),
                ), patch.object(camera_control.os, "kill"), patch.object(
                    camera_control.subprocess, "Popen", side_effect=launch
                ), patch.object(
                    camera_control.time, "monotonic", side_effect=clock
                ):
                    with self.assertRaises(error) as caught:
                        camera_control.acquire("test", 123)
                self.assertIn(current.decode("utf-8"), str(caught.exception))
                self.assertNotIn(old.decode("utf-8"), str(caught.exception))
                self.assertEqual(self.log.read_bytes(), old + current)


if __name__ == "__main__":
    unittest.main()
