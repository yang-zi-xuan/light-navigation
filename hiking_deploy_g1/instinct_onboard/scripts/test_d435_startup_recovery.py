"""Verify startup recovery ordering without accessing cameras or services."""

import ast
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call

SCRIPT = Path(__file__).with_name("stream_depth_history.py")


def recovery_api():
    tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
    tree.body = [
        node
        for node in tree.body
        if (isinstance(node, ast.ClassDef) and node.name == "DepthStartupError")
        or (isinstance(node, ast.FunctionDef) and node.name == "capture_with_recovery")
    ]
    handlers = {2: object(), 15: object()}

    def change_handler(signum, handler):
        previous = handlers[signum]
        handlers[signum] = handler
        return previous

    api = {
        "capture": Mock(),
        "reset_camera": Mock(),
        "print": Mock(),
        "signal": SimpleNamespace(
            SIGINT=2,
            SIGTERM=15,
            getsignal=Mock(side_effect=handlers.__getitem__),
            signal=Mock(side_effect=change_handler),
        ),
    }
    exec(compile(tree, str(SCRIPT), "exec"), api)
    return api, handlers


class Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def reset_api():
    tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
    tree.body = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "reset_camera"]
    device = Mock()
    device.get_info.return_value = "selected-camera"
    args = SimpleNamespace(serial=None)
    context = Mock()
    clock = Clock()
    api = {
        "rs": SimpleNamespace(camera_info=SimpleNamespace(serial_number="serial"), context=Mock(return_value=context)),
        "prepare_capture": Mock(),
        "time": clock,
        "print": Mock(),
    }
    exec(compile(tree, str(SCRIPT), "exec"), api)
    return api, device, args, context, clock


class StartupRecoveryTests(unittest.TestCase):
    def prepared(self):
        return (object(), object(), object(), object())

    def test_success_does_not_reset_or_repeat_capture(self):
        api, _ = recovery_api()
        args, prepared = object(), self.prepared()
        api["capture_with_recovery"](args, prepared)
        api["capture"].assert_called_once_with(args, prepared)
        api["reset_camera"].assert_not_called()

    def test_no_depth_resets_selected_device_then_uses_fresh_preparation(self):
        api, handlers = recovery_api()
        args, prepared, fresh = object(), self.prepared(), self.prepared()
        original_handlers = dict(handlers)
        error = api["DepthStartupError"]("No depth frames", no_depth_frames=True)
        events = []

        def capture(actual_args, actual_prepared):
            self.assertIs(actual_args, args)
            events.append(("capture", actual_prepared))
            if actual_prepared is prepared:
                # Real capture installs its own stop handlers while streaming.
                handlers[2] = object()
                handlers[15] = object()
                raise error
            self.assertIs(actual_prepared, fresh)

        def reset(device, actual_args):
            self.assertIs(device, prepared[1])
            self.assertIs(actual_args, args)
            self.assertEqual(handlers, original_handlers, "reset must remain cancellable by the startup handlers")
            events.append(("reset", device))
            return fresh

        api["capture"].side_effect = capture
        api["reset_camera"].side_effect = reset
        api["capture_with_recovery"](args, prepared)
        self.assertEqual(events, [("capture", prepared), ("reset", prepared[1]), ("capture", fresh)])
        api["reset_camera"].assert_called_once_with(prepared[1], args)

    def test_nonstartup_error_or_depth_with_wrong_clock_never_resets(self):
        for kind in ("ordinary", "wrong-clock", "interrupted", "keyboard-interrupt", "cleanup-failed"):
            with self.subTest(kind=kind):
                api, _ = recovery_api()
                if kind == "ordinary":
                    error = RuntimeError("Device busy")
                elif kind == "wrong-clock":
                    error = api["DepthStartupError"]("Depth uses hardware_clock")
                elif kind == "interrupted":
                    error = InterruptedError("Camera startup cancelled")
                elif kind == "keyboard-interrupt":
                    error = KeyboardInterrupt()
                else:
                    error = api["DepthStartupError"]("No depth frames", no_depth_frames=True)
                    error.cleanup_failed = True
                api["capture"].side_effect = error
                with self.assertRaises(type(error)) as raised:
                    api["capture_with_recovery"](object(), self.prepared())
                self.assertIs(raised.exception, error)
                self.assertEqual(api["capture"].call_count, 1)
                api["reset_camera"].assert_not_called()

    def test_second_startup_failure_is_not_retried_again(self):
        api, _ = recovery_api()
        args, prepared, fresh = object(), self.prepared(), self.prepared()
        first = api["DepthStartupError"]("First no depth", no_depth_frames=True)
        second = api["DepthStartupError"]("Still no depth", no_depth_frames=True)
        api["capture"].side_effect = [first, second]
        api["reset_camera"].return_value = fresh
        with self.assertRaisesRegex(api["DepthStartupError"], "Still no depth") as raised:
            api["capture_with_recovery"](args, prepared)
        self.assertIs(raised.exception, second)
        self.assertEqual(api["capture"].call_args_list, [call(args, prepared), call(args, fresh)])
        api["reset_camera"].assert_called_once_with(prepared[1], args)

    def test_cancellation_during_failed_capture_cleanup_does_not_reset(self):
        api, _ = recovery_api()
        error = api["DepthStartupError"]("No depth frames", no_depth_frames=True)
        error.cancelled = True
        api["capture"].side_effect = error
        with self.assertRaisesRegex(InterruptedError, "Camera startup cancelled") as raised:
            api["capture_with_recovery"](object(), self.prepared())
        self.assertIs(raised.exception.__cause__, error)
        self.assertEqual(api["capture"].call_count, 1)
        api["reset_camera"].assert_not_called()

    def test_reset_failure_or_cancellation_does_not_open_another_capture(self):
        for error in (RuntimeError("Camera did not reappear"), InterruptedError("Cancelled during reset")):
            with self.subTest(error=type(error).__name__):
                api, _ = recovery_api()
                api["capture"].side_effect = api["DepthStartupError"]("No depth", no_depth_frames=True)
                api["reset_camera"].side_effect = error
                with self.assertRaises(type(error)) as raised:
                    api["capture_with_recovery"](object(), self.prepared())
                self.assertIs(raised.exception, error)
                self.assertEqual(api["capture"].call_count, 1)
                self.assertEqual(api["reset_camera"].call_count, 1)


class CameraReenumerationTests(unittest.TestCase):
    def test_only_selected_serial_is_prepared_after_reset(self):
        api, device, args, context, _ = reset_api()
        other, selected = Mock(), Mock()
        other.get_info.return_value = "another-camera"
        selected.get_info.return_value = "selected-camera"
        context.query_devices.side_effect = [[other], [other, selected]]
        prepared = object()

        def prepare(actual_args):
            self.assertIs(actual_args, args)
            self.assertEqual(actual_args.serial, "selected-camera")
            return prepared

        api["prepare_capture"].side_effect = prepare
        self.assertIs(api["reset_camera"](device, args), prepared)
        device.hardware_reset.assert_called_once_with()
        self.assertEqual(context.query_devices.call_count, 2)
        api["prepare_capture"].assert_called_once_with(args)
        self.assertIsNone(args.serial)

    def test_partially_returned_interfaces_are_retried_and_serial_is_restored(self):
        api, device, args, context, _ = reset_api()
        args.serial = "original-selection"
        selected = Mock()
        selected.get_info.return_value = "selected-camera"
        context.query_devices.return_value = [selected]
        prepared, seen = object(), []

        def create_context():
            self.assertEqual(args.serial, "original-selection")
            return context

        def prepare(actual_args):
            seen.append(actual_args.serial)
            if len(seen) == 1:
                raise RuntimeError("RGB and HID interfaces have not returned")
            return prepared

        api["rs"].context.side_effect = create_context
        api["prepare_capture"].side_effect = prepare
        self.assertIs(api["reset_camera"](device, args), prepared)
        self.assertEqual(seen, ["selected-camera", "selected-camera"])
        self.assertEqual(args.serial, "original-selection")
        self.assertEqual(api["rs"].context.call_count, 2)
        device.hardware_reset.assert_called_once_with()

    def test_missing_selected_camera_times_out_without_preparing_other_devices(self):
        api, device, args, context, clock = reset_api()
        other = Mock()
        other.get_info.return_value = "another-camera"
        context.query_devices.return_value = [other]
        with self.assertRaisesRegex(RuntimeError, "selected-camera.*within 1 seconds"):
            api["reset_camera"](device, args, timeout=1)
        self.assertLessEqual(clock.now, 1.5)
        self.assertLessEqual(context.query_devices.call_count, 3)
        api["prepare_capture"].assert_not_called()
        self.assertIsNone(args.serial)
        device.hardware_reset.assert_called_once_with()

    def test_timeout_keeps_last_interface_error_and_restores_serial(self):
        api, device, args, context, clock = reset_api()
        args.serial = "original-selection"
        selected = Mock()
        selected.get_info.return_value = "selected-camera"
        context.query_devices.return_value = [selected]
        failure = RuntimeError("Motion interface is missing")
        api["prepare_capture"].side_effect = failure
        with self.assertRaisesRegex(RuntimeError, "last_error=Motion interface is missing") as raised:
            api["reset_camera"](device, args, timeout=1)
        self.assertIs(raised.exception.__cause__, failure)
        self.assertEqual(args.serial, "original-selection")
        self.assertLessEqual(clock.now, 1.5)
        self.assertLessEqual(api["prepare_capture"].call_count, 3)
        device.hardware_reset.assert_called_once_with()

    def test_cancellation_is_not_hidden_by_reenumeration_retry(self):
        for stage in ("enumerate", "prepare"):
            with self.subTest(stage=stage):
                api, device, args, context, _ = reset_api()
                selected = Mock()
                selected.get_info.return_value = "selected-camera"
                context.query_devices.return_value = [selected]
                failure = InterruptedError("Startup cancelled")
                if stage == "enumerate":
                    context.query_devices.side_effect = failure
                else:
                    api["prepare_capture"].side_effect = failure
                with self.assertRaisesRegex(InterruptedError, "Startup cancelled") as raised:
                    api["reset_camera"](device, args)
                self.assertIs(raised.exception, failure)
                self.assertEqual(context.query_devices.call_count, 1)
                self.assertIsNone(args.serial)
                device.hardware_reset.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
