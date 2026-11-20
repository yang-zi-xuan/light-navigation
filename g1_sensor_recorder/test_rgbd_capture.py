"""Foreground RGB-D ownership tests with a simulated shared camera and no devices."""
from contextlib import redirect_stderr, redirect_stdout
import importlib.util
import io
import os
from pathlib import Path
import signal
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


class RgbdCaptureTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        self.config = root / 'instinct_onboard/configs/g1_four_policies.yaml'
        self.config.parent.mkdir(parents=True)
        self.config.write_text('camera: {color_zmq_addr: rgb, history_zmq_addr: metric-depth, zmq_addr: raw}')
        self.owners = {'hiking:11'}
        self.camera = SimpleNamespace(ROOT=root, acquire=Mock(side_effect=self.acquire),
                                      release=Mock(side_effect=self.owners.discard))
        self.display = SimpleNamespace(preview=Mock(), wait_ready=Mock(), require_display=Mock())
        self.guard = SimpleNamespace(stop_previous=Mock())
        modules = patch.dict(sys.modules, {'camera_control': self.camera, 'rgbd_preview': self.display,
                                          'rgbd_process_guard': self.guard})
        modules.start()
        self.addCleanup(modules.stop)
        for sig in (signal.SIGINT, signal.SIGTERM):
            self.addCleanup(signal.signal, sig, signal.getsignal(sig))
        spec = importlib.util.spec_from_file_location('rgbd_capture_under_test', Path(__file__).with_name('rgbd_capture.py'))
        self.cli = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.cli)

    def acquire(self, owner, pid, config):
        self.assertEqual(pid, os.getpid())
        self.assertEqual(config, self.config)
        self.assertNotIn(owner, self.owners)
        self.owners.add(owner)
        return {'pid': 1234}

    def run_capture(self, preview=False):
        self.output = io.StringIO()
        with redirect_stdout(self.output), redirect_stderr(self.output):
            return self.cli.run(preview)

    def test_stopping_capture_releases_only_its_own_registration(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            with self.subTest(sig=sig):
                def interrupt(color, depth, stopped):
                    self.assertEqual((color, depth), ('rgb', 'metric-depth'))
                    self.assertFalse(stopped.is_set())
                    signal.raise_signal(sig)
                    self.assertTrue(stopped.is_set())

                self.display.wait_ready.side_effect = interrupt
                self.assertEqual(self.run_capture(), 0)
                self.assertEqual(self.owners, {'hiking:11'})
                self.camera.release.assert_called_with(self.camera.acquire.call_args.args[0])
                self.display.preview.assert_not_called()

    def test_preview_failure_after_acquisition_releases_owner_and_reports_error(self):
        self.display.preview.side_effect = RuntimeError('display failed')
        self.assertEqual(self.run_capture(preview=True), 1)
        self.assertIn('display failed', self.output.getvalue())
        self.assertEqual(self.owners, {'hiking:11'})
        self.camera.release.assert_called_once_with(self.camera.acquire.call_args.args[0])

    def test_acquisition_failure_does_not_open_preview(self):
        self.camera.acquire.side_effect = RuntimeError('capture unavailable')
        self.assertEqual(self.run_capture(preview=True), 1)
        self.assertIn('capture unavailable', self.output.getvalue())
        self.display.preview.assert_not_called()
        self.assertEqual(self.owners, {'hiking:11'})

    def test_unavailable_desktop_leaves_camera_ownership_alone(self):
        self.display.require_display.side_effect = RuntimeError('no desktop')
        self.assertEqual(self.run_capture(preview=True), 1)
        self.camera.acquire.assert_not_called()
        self.camera.release.assert_not_called()
        self.guard.stop_previous.assert_not_called()

    def test_replacement_finishes_before_acquiring_and_unlocks_before_preview(self):
        events = []
        lock = SimpleNamespace(close=lambda: events.append('unlock'))
        self.guard.stop_previous.side_effect = lambda: events.append('stop')
        self.camera.acquire.side_effect = lambda *_: events.append('acquire') or {'pid': 1234}
        self.display.preview.side_effect = lambda *_: events.append('preview')
        with redirect_stdout(io.StringIO()):
            self.assertEqual(self.cli.run(True, lock), 0)
        self.assertEqual(events, ['stop', 'acquire', 'unlock', 'preview'])

    def test_replacement_failure_never_changes_shared_ownership_and_unlocks(self):
        self.guard.stop_previous.side_effect = RuntimeError('old capture still running')
        lock = Mock()
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
            self.assertEqual(self.cli.run(False, lock), 1)
        self.camera.acquire.assert_not_called()
        self.camera.release.assert_not_called()
        lock.close.assert_called_once_with()

    def test_interruption_during_replacement_does_not_release_an_owner(self):
        self.guard.stop_previous.side_effect = KeyboardInterrupt
        lock = Mock()
        with redirect_stdout(io.StringIO()):
            self.assertEqual(self.cli.run(False, lock), 0)
        self.camera.acquire.assert_not_called()
        self.camera.release.assert_not_called()
        lock.close.assert_called_once_with()


if __name__ == '__main__':
    unittest.main()
