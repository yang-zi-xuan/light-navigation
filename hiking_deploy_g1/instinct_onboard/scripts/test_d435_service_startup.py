"""Exercise the real streamer entry point without opening sensors or controllers."""
import ast
import os
import sys
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


SCRIPT = Path(__file__).with_name("stream_depth_history.py")
STRICT_ARGS = SimpleNamespace(if_free=False)


def entry(run, running=None, clock=None, prepare=None):
    tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.ClassDef))
                 and node.name in {"main", "CameraBusyError"}]
    capture = Mock()
    namespace = {"subprocess": SimpleNamespace(run=run, PIPE=-1, STDOUT=-2, DEVNULL=-3),
                 "sys": sys,
                 "signal": SimpleNamespace(SIGINT=2, SIGTERM=15, SIG_IGN=1, signal=Mock(), getsignal=Mock()),
                 "time": SimpleNamespace(monotonic=clock or Mock(return_value=1), sleep=Mock()),
                 "video_hub_running": running or Mock(side_effect=[False, True]),
                 "parse_args": Mock(return_value=STRICT_ARGS), "capture": capture,
                 "capture_with_recovery": capture,
                 "prepare_capture": prepare or Mock(return_value="prepared-camera")}
    exec(compile(tree, str(SCRIPT), "exec"), namespace)
    return namespace["main"], capture


def state(code, status, enable=1):
    return SimpleNamespace(returncode=code, stdout=(
        "get service state success. name:video_hub_pc4, starttime:1, status:%d, enable:%d\n" % (status, enable)))


class ServiceStartupTests(unittest.TestCase):
    def test_video_is_restored_after_recovery_finishes_not_between_attempts(self):
        events = []

        def service(command, **kwargs):
            operation = command[1]
            if operation == "getservice":
                return state(0, 0)
            events.append(operation)
            return SimpleNamespace(returncode=0)

        main, capture = entry(service)
        api = main.__globals__
        tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
        tree.body = [
            node for node in tree.body
            if (isinstance(node, ast.ClassDef) and node.name == "DepthStartupError")
            or (isinstance(node, ast.FunctionDef) and node.name == "capture_with_recovery")
        ]
        exec(compile(tree, str(SCRIPT), "exec"), api)
        args, prepared, fresh = STRICT_ARGS, (object(), object(), object(), object()), object()
        api["prepare_capture"].return_value = prepared

        def attempt(actual_args, actual_prepared):
            self.assertEqual(actual_args, args)
            events.append("capture")
            if actual_prepared is prepared:
                raise api["DepthStartupError"]("No depth frames", no_depth_frames=True)
            self.assertIs(actual_prepared, fresh)

        def reset(device, actual_args):
            self.assertIs(device, prepared[1])
            self.assertEqual(actual_args, args)
            events.append("reset")
            return fresh

        capture.side_effect = attempt
        api["reset_camera"] = Mock(side_effect=reset)
        api["print"] = Mock()
        main()
        self.assertEqual(events, ["stopservice", "capture", "reset", "capture", "startservice"])

    def test_if_free_runs_without_native_service_commands_or_camera_reset(self):
        run = Mock()
        main, capture = entry(run)
        api = main.__globals__
        api["parse_args"].return_value = SimpleNamespace(if_free=True)
        api["capture_with_recovery"] = Mock()
        main()
        capture.assert_called_once()
        run.assert_not_called()
        api["capture_with_recovery"].assert_not_called()

    def test_cli_reports_busy_only_after_successful_restoration(self):
        for restore_code in (0, 9):
            with self.subTest(restore_code=restore_code):
                run = Mock(side_effect=[state(0, 0), SimpleNamespace(returncode=0),
                                        SimpleNamespace(returncode=restore_code)])
                main, capture = entry(run)
                api = main.__globals__
                capture.side_effect = api["CameraBusyError"]("camera busy")
                api.update(__name__="__main__", os=os, print=Mock())
                tree = ast.parse(SCRIPT.read_text())
                tree.body = [tree.body[-1]]  # Execute the streamer's actual CLI exit mapping.
                if restore_code == 0:
                    with self.assertRaises(SystemExit) as caught:
                        exec(compile(tree, str(SCRIPT), "exec"), api)
                    self.assertEqual(caught.exception.code, 75)
                else:
                    with self.assertRaisesRegex(RuntimeError, "Failed to restore"):
                        exec(compile(tree, str(SCRIPT), "exec"), api)
                self.assertEqual(run.call_args_list[-1].args[0][1], "startservice")

    def test_stopped_service_with_exit_one_still_starts_capture(self):
        run = Mock(return_value=state(1, 1))
        main, capture = entry(run)
        main()
        capture.assert_called_once_with(STRICT_ARGS, "prepared-camera")
        self.assertEqual(run.call_count, 1)

    def test_running_service_is_stopped_and_restored(self):
        run = Mock(side_effect=[state(0, 0), SimpleNamespace(returncode=1),
                                SimpleNamespace(returncode=1)])
        main, capture = entry(run)
        main()
        capture.assert_called_once()
        operations = [call.args[0] for call in run.call_args_list]
        self.assertEqual(operations[1], ["/unitree/sbin/mscli", "stopservice", "video_hub_pc4"])
        self.assertEqual(operations[2], ["/unitree/sbin/mscli", "startservice", "video_hub_pc4"])

    def test_a_running_service_is_handled_even_when_autostart_is_disabled(self):
        run = Mock(side_effect=[state(0, 0, enable=0), SimpleNamespace(returncode=0),
                                SimpleNamespace(returncode=0)])
        main, capture = entry(run)
        main()
        capture.assert_called_once()
        self.assertEqual(run.call_count, 3)

    def test_actual_query_errors_are_not_mistaken_for_a_stopped_service(self):
        for query in [SimpleNamespace(returncode=1, stdout="get service state failed"),
                      SimpleNamespace(returncode=2, stdout=state(1, 1).stdout),
                      SimpleNamespace(returncode=1, stdout=state(1, 1).stdout.replace("status:1", "status:9")),
                      SimpleNamespace(returncode=1, stdout=state(1, 1).stdout.replace("name:video_hub_pc4,", "name:other,"))]:
            with self.subTest(query=query):
                run = Mock(return_value=query)
                main, capture = entry(run)
                with self.assertRaisesRegex(RuntimeError, "Failed to query video_hub_pc4"):
                    main()
                capture.assert_not_called()
                self.assertEqual(run.call_count, 1)

    def test_capture_failure_still_restores_the_previously_running_service(self):
        run = Mock(side_effect=[state(0, 0), SimpleNamespace(returncode=0),
                                SimpleNamespace(returncode=0)])
        main, capture = entry(run)
        capture.side_effect = RuntimeError("test capture failure")
        with self.assertRaisesRegex(RuntimeError, "test capture failure"):
            main()
        self.assertEqual(run.call_args_list[2].args[0], ["/unitree/sbin/mscli", "startservice", "video_hub_pc4"])

    def test_unsupported_profiles_leave_existing_video_service_untouched(self):
        run = Mock()
        prepare = Mock(side_effect=RuntimeError("Unsupported RealSense stream profiles: USB 2.1"))
        main, capture = entry(run, prepare=prepare)
        with self.assertRaisesRegex(RuntimeError, "USB 2.1"):
            main()
        prepare.assert_called_once_with(STRICT_ARGS)
        run.assert_not_called()
        capture.assert_not_called()

    def test_term_during_stop_restores_service_and_previous_signal_handlers(self):
        run = Mock()
        main, capture = entry(run, running=Mock(return_value=True))
        signal_api = main.__globals__["signal"]

        def service(command, **kwargs):
            if command[1] == "getservice":
                return state(0, 0)
            if command[1] == "stopservice":
                handler = signal_api.signal.call_args_list[0].args[1]
                handler(signal_api.SIGTERM, None)
            return SimpleNamespace(returncode=0)

        run.side_effect = service
        with self.assertRaisesRegex(InterruptedError, "cancelled by signal 15"):
            main()
        capture.assert_not_called()
        self.assertEqual(run.call_args_list[-1].args[0][1], "startservice")
        self.assertEqual(signal_api.signal.call_args_list[-2].args[0], signal_api.SIGINT)
        self.assertEqual(signal_api.signal.call_args_list[-1].args[0], signal_api.SIGTERM)
        self.assertTrue(all(call.kwargs["timeout"] == 5 for call in run.call_args_list))

    def test_restore_error_is_reported_without_masking_capture_failure(self):
        run = Mock(side_effect=[state(0, 0), SimpleNamespace(returncode=0), SimpleNamespace(returncode=9)])
        main, capture = entry(run)
        capture.side_effect = RuntimeError("original capture failure")
        main.__globals__["print"] = Mock()
        with self.assertRaisesRegex(RuntimeError, "original capture failure"):
            main()
        self.assertIn("restoration failed", main.__globals__["print"].call_args.args[0])


def process_check():
    tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "video_hub_running"]
    namespace = {"Path": Path, "os": os}
    exec(compile(tree, str(SCRIPT), "exec"), namespace)
    return namespace["video_hub_running"]


def fake_process(root, pid, state, name="videohub_pc4"):
    path = root / str(pid)
    path.mkdir(exist_ok=True)
    (path / "stat").write_text("%d (%s) %s 1 0 0\n" % (pid, name, state))
    return path


class VideoProcessTests(unittest.TestCase):
    def test_running_and_sleeping_processes_hold_the_camera(self):
        running = process_check()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for state_code in ("R", "S", "D", "T"):
                fake_process(root, 11, state_code)
                with self.subTest(state=state_code):
                    self.assertTrue(running(root))

    def test_match_native_video_only_when_its_device_argument_belongs_to_this_camera(self):
        running = process_check()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            process = fake_process(root, 11, "S")
            nodes = [Path("/dev/video0"), Path("/dev/video4")]
            self.assertFalse(running(root, video_nodes=nodes))
            (process / "cmdline").write_bytes(b"videohub_pc4\0/dev/video10\0")
            self.assertFalse(running(root, video_nodes=nodes))
            (process / "cmdline").write_bytes(b"videohub_pc4\0/dev/video4\0")
            self.assertTrue(running(root, video_nodes=nodes))
            fake_process(root, 11, "Z")
            self.assertFalse(running(root, video_nodes=nodes))

    def test_dead_children_do_not_hold_the_camera_or_prove_restart(self):
        running = process_check()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fake_process(root, 11, "Z")
            fake_process(root, 12, "X")
            fake_process(root, 13, "S", "other_service")
            self.assertFalse(running(root))
            fake_process(root, 14, "S")
            self.assertTrue(running(root))

    def test_process_exit_during_stat_read_is_ignored(self):
        running = process_check()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fake_process(root, 11, "R")
            for error in (FileNotFoundError(), ProcessLookupError()):
                with self.subTest(error=type(error).__name__), patch.object(Path, "read_text", side_effect=error):
                    self.assertFalse(running(root))

    def test_stop_can_leave_a_zombie_and_restart_needs_a_live_process(self):
        running = process_check()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fake_process(root, 11, "R")
            calls = []

            def service(command, **kwargs):
                calls.append(command[1])
                if command[1] == "getservice":
                    return state(0, 0)
                if command[1] == "stopservice":
                    fake_process(root, 11, "Z")
                elif command[1] == "startservice":
                    self.assertFalse(running(root))
                    fake_process(root, 12, "S")
                return SimpleNamespace(returncode=0)

            main, capture = entry(service, running=lambda: running(root))
            main()
            capture.assert_called_once_with(STRICT_ARGS, "prepared-camera")
            self.assertEqual(calls, ["getservice", "stopservice", "startservice"])
            self.assertEqual((root / "11/stat").read_text().split(") ")[1][0], "Z")

    def test_stop_timeout_stays_five_seconds_and_restores_service(self):
        run = Mock(side_effect=[state(0, 0), SimpleNamespace(returncode=0), SimpleNamespace(returncode=0)])
        main, capture = entry(run, running=Mock(return_value=True), clock=Mock(side_effect=[1, 6, 7]))
        with self.assertRaisesRegex(RuntimeError, "did not release the camera within 5 seconds"):
            main()
        capture.assert_not_called()
        self.assertEqual(run.call_args_list[-1].args[0][1], "startservice")

    def test_zombie_does_not_short_circuit_restart_timeout(self):
        running = process_check()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            fake_process(root, 11, "Z")
            run = Mock(side_effect=[state(0, 0), SimpleNamespace(returncode=0), SimpleNamespace(returncode=0)])
            main, capture = entry(run, running=lambda: running(root), clock=Mock(side_effect=[1, 2, 7]))
            with self.assertRaisesRegex(RuntimeError, "did not restart within 5 seconds"):
                main()
            capture.assert_called_once()


if __name__ == "__main__":
    unittest.main()
