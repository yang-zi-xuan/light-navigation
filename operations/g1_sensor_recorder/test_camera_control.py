"""Check startup diagnostics without ZMQ, camera hardware, or child processes."""

import importlib.util
import os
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
        paths = patch.multiple(camera_control, ROOT=self.root, LOG_FILE=self.log, LOCK_FILE=self.root / "camera.lock",
                               PID_FILE=self.root / "camera.pid")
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
            return SimpleNamespace(pid=1234, poll=Mock(return_value=1))

        for error, clock in ((RuntimeError, [0, 1]), (TimeoutError, [0, camera_control.STARTUP_TIMEOUT + 1])):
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

    def test_cli_propagates_busy_only_after_successful_child_and_manager_cleanup(self):
        for code, cleanup_error in ((75, None), (1, None), (75, OSError("PID cleanup failed"))):
            with self.subTest(code=code, cleanup_error=cleanup_error):
                child = Mock(pid=1234)
                child.poll.return_value = code
                with patch.multiple(camera_control, _status=Mock(return_value=None), _saved_pid=Mock(return_value=None),
                                    _capture_launch=Mock(return_value=(self.root, ["unused"], {})),
                                    _cancel_start=Mock(side_effect=cleanup_error)), patch.object(
                    camera_control.subprocess, "Popen", return_value=child
                ), patch.object(camera_control.os, "kill"), patch.object(
                    sys, "argv", ["camera_control.py", "acquire", "--owner", "test", "--pid", "123", "--if-free"]
                ), patch("builtins.print"):
                    if code == 75 and cleanup_error is None:
                        self.assertEqual(camera_control.main(), 75)
                    else:
                        with self.assertRaises(RuntimeError) as raised:
                            camera_control.main()
                        self.assertIs(type(raised.exception), RuntimeError)
                    self.assertTrue(camera_control._capture_launch.call_args.kwargs["if_free"])

    def test_camera_reset_recovery_can_finish_after_the_previous_startup_limit(self):
        process = Mock(pid=1234)
        process.poll.return_value = None
        ready = {"ok": True, "owners": {}}
        with patch.multiple(
            camera_control,
            _status=Mock(side_effect=[None, None, ready]),
            _saved_pid=Mock(return_value=None),
            _save_pid=Mock(),
            _capture_launch=Mock(return_value=(self.root, ["unused"], {})),
            _request=Mock(return_value=ready),
        ), patch.object(camera_control.os, "kill"), patch.object(
            camera_control.subprocess, "Popen", return_value=process
        ), patch.object(camera_control.time, "monotonic", side_effect=[0, 1, 50]), patch.object(
            camera_control.time, "sleep"
        ):
            self.assertEqual(camera_control.acquire("test", 123), ready)
        process.send_signal.assert_not_called()

    def test_failed_or_interrupted_start_cancels_only_its_new_child(self):
        for failure in (TimeoutError, KeyboardInterrupt):
            process = Mock(pid=1234)
            process.poll.return_value = None
            status = Mock(return_value=None)
            clock = [0, camera_control.STARTUP_TIMEOUT + 1]
            if failure is KeyboardInterrupt:
                status.side_effect = [None, KeyboardInterrupt()]
                clock = [0, 1]
            with self.subTest(failure=failure.__name__), patch.multiple(
                camera_control, _status=status,
                _capture_launch=Mock(return_value=(self.root, ["unused"], {})),
            ), patch.object(camera_control.os, "kill"), patch.object(
                camera_control.subprocess, "Popen", return_value=process
            ), patch.object(camera_control.time, "monotonic", side_effect=clock):
                with self.assertRaises(failure):
                    camera_control.acquire("test", 123)
                process.send_signal.assert_called_once_with(camera_control.signal.SIGTERM)
                process.wait.assert_called_once_with(timeout=camera_control.STARTUP_CANCEL_TIMEOUT)
                self.assertFalse(camera_control.PID_FILE.exists())

    def test_unfinished_cleanup_keeps_pid_to_prevent_a_replacement(self):
        process = Mock(pid=1234)
        process.poll.return_value = None
        process.wait.side_effect = camera_control.subprocess.TimeoutExpired("capture", 15)
        camera_control._save_pid(process.pid)
        with self.assertRaisesRegex(RuntimeError, "no replacement was started"):
            camera_control._cancel_start(process)
        self.assertEqual(camera_control._saved_pid(), process.pid)
        process.kill.assert_not_called()

    def test_profile_conflict_only_skips_a_healthy_existing_stream(self):
        profile = {"stream": "stream.depth", "intrinsics": {"width": 848, "height": 480}, "fps": 60}
        status = {"pid": 234, "owners": {"recording": 1234}, "calibration": {"profiles": [profile]}}
        config = self.root / "camera.yaml"
        load = Mock(return_value={"camera": {"raw_size": [640, 480], "stream_fps": 60}})
        modules = {"instinct_onboard.policy_config": SimpleNamespace(load_policy_config=load)}
        for if_free in (True, False):
            for existing in (True, False):
                with self.subTest(if_free=if_free, existing=existing), patch.dict(sys.modules, modules), patch.multiple(
                    camera_control, _status=Mock(side_effect=[status] if existing else [None, status]),
                    _saved_pid=Mock(return_value=None), _save_pid=Mock(), _cancel_start=Mock(), _request=Mock(),
                    _capture_launch=Mock(return_value=(self.root, ["fake"], {}))
                ), patch.object(camera_control.os, "kill"), patch.object(camera_control.subprocess, "Popen") as launch:
                    with self.assertRaisesRegex(RuntimeError, "differs from requested") as raised:
                        camera_control.acquire("test", 123, config, if_free=if_free)
                    self.assertIs(type(raised.exception), camera_control.CameraBusyError if if_free and existing else RuntimeError)
                    camera_control._request.assert_not_called()
                    self.assertEqual(launch.call_count, int(not existing))
                    self.assertEqual(camera_control._cancel_start.call_count, int(not existing))
        self.assertEqual(status["owners"], {"recording": 1234})

    def test_bad_policy_or_status_remains_a_hard_error_with_existing_capture(self):
        config = self.root / "camera.yaml"
        # Use the deployment's real YAML/variant loader, leaving device I/O mocked.
        source = SCRIPT.parents[2] / "hiking_deploy_g1/instinct_onboard/instinct_onboard/policy_config.py"
        spec = importlib.util.spec_from_file_location("profile_test_policy", source)
        loader = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(loader)
        good_policy = "policies: {d435_student: {}}\ncamera: {raw_size: [640, 480], stream_fps: 60}\n"
        profile = {"stream": "stream.depth", "intrinsics": {"width": 848, "height": 480}, "fps": 60}
        status = {"pid": 234, "owners": {"recording": 1234}, "calibration": {"profiles": [profile]}}
        for policy_text, state in (
            ("policies: [", status),
            (good_policy.replace("[640, 480]", "[-1, 480]"), status),
            (good_policy.replace("fps: 60", "fps: 31"), status),
            (good_policy, dict(status, calibration={"profiles": []})),
            (good_policy, dict(status, calibration={"profiles": [dict(profile, fps="60")]})),
            (good_policy, dict(status, pid=None)),
            (good_policy, dict(status, owners={"recording": None})),
        ):
            config.write_text(policy_text)
            with self.subTest(policy=policy_text, status=state), patch.dict(
                sys.modules, {"instinct_onboard.policy_config": loader}
            ), patch.object(camera_control, "_status", return_value=state), patch.object(
                camera_control.os, "kill"
            ), patch.object(camera_control, "_request") as register:
                with self.assertRaises((ValueError, loader.yaml.YAMLError)):
                    camera_control.acquire("test", 123, config, if_free=True)
                register.assert_not_called()

    def test_existing_shared_capture_is_reused_without_spawning_or_cancelling(self):
        status = {"ok": True, "owners": {"recording": 1234}}
        with patch.multiple(camera_control, _status=Mock(return_value=status),
                            _request=Mock(return_value=status)), patch.object(
            camera_control.os, "kill"
        ), patch.object(camera_control.subprocess, "Popen") as launch, patch.object(
            camera_control, "_cancel_start"
        ) as cancel:
            for if_free in (True, False):
                self.assertEqual(camera_control.acquire("test", 123, if_free=if_free), status)
        launch.assert_not_called()
        cancel.assert_not_called()


class CameraCpuSchedulingTests(unittest.TestCase):
    def test_capture_uses_configured_python_when_checkout_has_no_venv(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            root = base / 'Astra Navigation'
            config = root / 'instinct_onboard/configs/camera.yaml'
            config.parent.mkdir(parents=True)
            config.write_text('')
            script = root / 'instinct_onboard/scripts/stream_depth_history.py'
            script.parent.mkdir()
            script.write_text('')
            python = base / 'old g1/venv/bin/python'
            python.parent.mkdir(parents=True)
            python.touch()
            with patch.object(camera_control, 'ROOT', root), patch.dict(
                os.environ, {'HIKING_ROS_PYTHON': str(python)}
            ):
                deploy, command, environment = camera_control._capture_launch(config)
            self.assertEqual(deploy, root)
            self.assertEqual(command[5:8], [str(python), '-u', str(script)])
            self.assertEqual(environment['HIKING_ROS_PYTHON'], str(python))

    def test_capture_runs_in_critical_sensors_independent_of_owner_role(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            config = root / 'instinct_onboard/configs/camera.yaml'
            config.parent.mkdir(parents=True)
            config.write_text('color_zmq_addr: tcp://127.0.0.1:5598\n')
            script = root / 'instinct_onboard/scripts/stream_depth_history.py'
            script.parent.mkdir()
            script.write_text('# supports --color-bind\n')
            python = root / '.venv/bin/python'
            python.parent.mkdir(parents=True)
            python.touch()
            marker = root / 'scheduler.json'
            for installed in (False, True):
                with self.subTest(installed=installed):
                    if installed:
                        marker.write_text('{}')
                    with patch.object(camera_control, 'CPU_SCHEDULER_CONFIG', marker), patch.dict(
                        os.environ, {'HIKING_ROS_PYTHON': str(root / 'other/python')}
                    ):
                        deploy, command, environment = camera_control._capture_launch(config)
                    scheduler = (camera_control.INSTALLED_CPU_SCHEDULER if installed
                                 else camera_control.WORKSPACE_CPU_SCHEDULER)
                    self.assertEqual(command[:5], ['/usr/bin/python3', str(scheduler),
                                                   'run', 'critical-sensors', '--'])
                    self.assertEqual(command[5:8], [str(python), '-u', str(script)])
                    self.assertNotIn("--if-free", command)
                    with self.assertRaisesRegex(RuntimeError, "does not support non-disruptive acquisition"):
                        camera_control._capture_launch(config, if_free=True)
                    script.write_text('# supports --color-bind and --if-free\n')
                    self.assertIn("--if-free", camera_control._capture_launch(config, if_free=True)[1])
                    script.write_text('# supports --color-bind\n')
                    self.assertEqual(command[-2:], ['--color-bind', 'tcp://127.0.0.1:5598'])
                    self.assertEqual(deploy, root)
                    self.assertTrue(environment['PYTHONPATH'].startswith(str(root / 'instinct_onboard')))


if __name__ == "__main__":
    unittest.main()
