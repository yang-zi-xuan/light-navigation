"""Exercise camera release and retry paths using fake processes and SDK sensors."""

import ast
import errno
import os
import queue
import re
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

SCRIPT = Path(__file__).with_name("stream_depth_history.py")
HELPERS = {
    "camera_video_nodes",
    "CameraBusyError",
    "camera_device_users",
    "camera_occupancy_details",
    "wait_for_camera_release",
    "close_camera_sensors",
    "open_camera_sensors",
}


class Clock:
    def __init__(self):
        self.now = 0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def load_api(names=HELPERS, **namespace):
    tree = ast.parse(SCRIPT.read_text())
    tree.body = [node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name in names]
    api = {"Path": Path, "os": os, "errno": errno, "re": re, "time": Clock(), "print": Mock()}
    api.update(namespace)
    exec(compile(tree, str(SCRIPT), "exec"), api)
    return api


class DeviceOwnershipTests(unittest.TestCase):
    def make_usb_camera(self, root, usb_name, serial, names):
        bus = root / "devices/usb2"
        bus.mkdir(parents=True, exist_ok=True)
        (bus / "serial").write_text("shared-root-hub")
        (bus / "idVendor").write_text("1d6b\n")
        (bus / "idProduct").write_text("0003\n")
        usb = bus / usb_name
        usb.mkdir()
        (usb / "serial").write_text(serial)
        (usb / "idVendor").write_text("8086\n")
        (usb / "idProduct").write_text("0b3a\n")
        physical_ports = []
        for index, name in enumerate(names):
            interface = usb / (usb_name + ":1." + str(index))
            node = interface / "video4linux" / name
            node.mkdir(parents=True)
            entry = root / "class" / name
            entry.mkdir(parents=True)
            (entry / "device").symlink_to(interface)
            physical_ports.append(node)
        return physical_ports

    def test_serial_mapping_excludes_other_cameras(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name, serial in (("video0", "target"), ("video1", "target"), ("video4", "other")):
                usb = root / "usb" / name
                interface = usb / "interface"
                interface.mkdir(parents=True)
                (usb / "serial").write_text(serial)
                entry = root / "class" / name
                entry.mkdir(parents=True)
                (entry / "device").symlink_to(interface)
            api = load_api()
            self.assertEqual(
                api["camera_video_nodes"]("target", root / "class", root / "dev"),
                [root / "dev/video0", root / "dev/video1"],
            )
            self.assertEqual(api["camera_video_nodes"]("missing", root / "class", root / "dev"), [])

    def test_physical_port_maps_all_interfaces_when_sdk_and_usb_serials_differ(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            ports = self.make_usb_camera(root, "2-2.2", "261723062864", ("video0", "video2"))
            self.make_usb_camera(root, "2-2.3", "different-camera", ("video4",))
            api = load_api()
            self.assertEqual(
                api["camera_video_nodes"](
                    "261822073820", root / "class", root / "dev", physical_port=str(ports[0])
                ),
                [root / "dev/video0", root / "dev/video2"],
            )

    def test_physical_port_does_not_add_another_camera_with_matching_serial(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            ports = self.make_usb_camera(root, "2-2.2", "usb-serial", ("video0", "video1"))
            self.make_usb_camera(root, "2-2.3", "sdk-serial", ("video4",))
            api = load_api()
            self.assertEqual(
                api["camera_video_nodes"](
                    "sdk-serial", root / "class", root / "dev", physical_port=str(ports[1])
                ),
                [root / "dev/video0", root / "dev/video1"],
            )

    def test_unmatched_physical_port_and_serial_do_not_guess_by_video_name(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.make_usb_camera(root, "2-2.2", "other-camera", ("video0", "video1"))
            api = load_api()
            self.assertEqual(
                api["camera_video_nodes"](
                    "missing", root / "class", root / "dev", physical_port=str(root / "missing/video0")
                ),
                [],
            )

    def test_only_selected_nodes_and_other_processes_are_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            target = root / "video0"
            for pid, name, node in (
                (101, "capture", target),
                (102, "phone", root / "video9"),
                (os.getpid(), "self", target),
            ):
                process = root / str(pid)
                (process / "fd").mkdir(parents=True)
                (process / "comm").write_text(name + "\n")
                (process / "fd/3").symlink_to(node)
                (process / "fd/4").symlink_to(node)
            owners, unreadable = load_api()["camera_device_users"]([target], root)
            self.assertEqual(owners, [(101, "capture", [str(target)])])
            self.assertEqual(unreadable, 0)

    def test_unreadable_processes_are_counted_without_claiming_free_device(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "101/fd").mkdir(parents=True)
            real_iterdir = Path.iterdir

            def iterdir(path):
                if path == root / "101/fd":
                    raise PermissionError("root FD table")
                return real_iterdir(path)

            api = load_api()
            with patch.object(Path, "iterdir", iterdir):
                self.assertEqual(api["camera_device_users"]([root / "video0"], root), ([], 1))
            api["camera_device_users"] = Mock(return_value=([], 1))
            details = api["camera_occupancy_details"]([root / "video0"])
            self.assertIn("inaccessible", details)
            self.assertIn("cannot be ruled out", details)
            self.assertIn("SDK must still verify", details)

    def test_release_wait_stops_when_visible_owner_exits(self):
        api = load_api()
        api["camera_device_users"] = Mock(side_effect=[([(101, "capture", ["/dev/video0"])], 0), ([], 1)])
        api["camera_occupancy_details"] = Mock(return_value="test diagnostics")
        api["wait_for_camera_release"]([Path("/dev/video0")])
        self.assertAlmostEqual(api["time"].now, 0.2)

    def test_persistent_holder_blocks_startup_with_pid_diagnostic(self):
        api = load_api()
        api["camera_device_users"] = Mock(return_value=([(101, "capture", ["/dev/video0"])], 0))
        with self.assertRaisesRegex(api["CameraBusyError"], "PID 101.*capture"):
            api["wait_for_camera_release"]([Path("/dev/video0")], timeout=0.5)
        self.assertLess(api["time"].now, 0.8)

    def test_missing_mapping_is_reported_and_left_to_sdk_validation(self):
        api = load_api()
        api["wait_for_camera_release"]([])
        self.assertIn("ownership is unknown", api["print"].call_args.args[0])


class OpenRetryTests(unittest.TestCase):
    def api(self):
        api = load_api()
        api["camera_occupancy_details"] = Mock(return_value="PID 101 (capture): /dev/video0")
        return api

    def test_busy_second_sensor_releases_first_before_retry(self):
        api = self.api()
        depth, color = Mock(), Mock()
        order = []
        depth.close.side_effect = lambda: order.append("close-depth")
        color.open.side_effect = [RuntimeError("Device or resource busy"), None]
        depth.open.side_effect = lambda profiles: order.append("open-depth")
        opened = api["open_camera_sensors"]([(depth, ["depth"]), (color, ["color"])], [], lambda: False)
        self.assertEqual(opened, [depth, color])
        self.assertEqual(order, ["open-depth", "close-depth", "open-depth"])
        self.assertEqual(color.open.call_count, 2)
        color.close.assert_not_called()

    def test_os_errno_busy_is_retried(self):
        api = self.api()
        sensor = Mock()
        sensor.open.side_effect = [OSError(errno.EBUSY, "busy"), None]
        self.assertEqual(api["open_camera_sensors"]([(sensor, [])], [], lambda: False), [sensor])
        self.assertEqual(sensor.open.call_count, 2)

    def test_persistent_busy_is_bounded_and_reports_ownership(self):
        api = self.api()
        sensor = Mock()
        sensor.open.side_effect = RuntimeError("xioctl failed, errno=16")
        with self.assertRaisesRegex(api["CameraBusyError"], "remained busy.*PID 101") as raised:
            api["open_camera_sensors"]([(sensor, [])], [], lambda: False, timeout=0.5)
        self.assertLessEqual(sensor.open.call_count, 4)
        self.assertIs(raised.exception.__cause__, sensor.open.side_effect)

    def test_other_sdk_errno_is_not_classified_as_busy(self):
        api = self.api()
        for text in ("errno=160", "errno=5 Last Error: Device or resource busy"):
            sensor = Mock()
            sensor.open.side_effect = RuntimeError(text)
            with self.subTest(error=text), self.assertRaises(RuntimeError) as caught:
                api["open_camera_sensors"]([(sensor, [])], [], lambda: False, timeout=0)
            self.assertIs(caught.exception, sensor.open.side_effect)
            sensor.open.assert_called_once()

    def test_nonbusy_error_does_not_retry_and_releases_partial_open(self):
        api = self.api()
        depth, color = Mock(), Mock()
        error = RuntimeError("Unsupported format")
        color.open.side_effect = error
        with self.assertRaisesRegex(RuntimeError, "Unsupported format") as raised:
            api["open_camera_sensors"]([(depth, []), (color, [])], [], lambda: False)
        self.assertIs(raised.exception, error)
        depth.close.assert_called_once()
        self.assertEqual(color.open.call_count, 1)
        self.assertEqual(api["time"].now, 0)

    def test_failed_cleanup_prevents_reopen(self):
        api = self.api()
        depth, color = Mock(), Mock()
        depth.close.side_effect = RuntimeError("close failed")
        color.open.side_effect = RuntimeError("Device or resource busy")
        with self.assertRaisesRegex(RuntimeError, "cleanup failed.*close failed"):
            api["open_camera_sensors"]([(depth, []), (color, [])], [], lambda: False)
        self.assertEqual(depth.open.call_count, 1)

    def test_cancellation_after_open_closes_sensor_without_retry(self):
        api = self.api()
        sensor = Mock()
        cancelled = Mock(side_effect=[False, True, True])
        with self.assertRaisesRegex(InterruptedError, "cancelled"):
            api["open_camera_sensors"]([(sensor, [])], [], cancelled)
        sensor.close.assert_called_once()
        self.assertEqual(sensor.open.call_count, 1)

    def test_cleanup_attempts_all_stops_and_closes_after_error(self):
        api = self.api()
        first, second = Mock(), Mock()
        second.stop.side_effect = RuntimeError("disconnected")
        first.close.side_effect = RuntimeError("close failed")
        errors = api["close_camera_sensors"]([first, second], [first, second])
        for sensor in (first, second):
            sensor.stop.assert_called_once()
            sensor.close.assert_called_once()
        self.assertEqual(len(errors), 2)


class CaptureReadinessTests(unittest.TestCase):
    def capture_api(self):
        depth, color = Mock(), Mock()
        profiles = []
        for stream in ("depth", "color"):
            profile = Mock()
            profile.stream_type.return_value = stream
            profile.is_video_stream_profile.return_value = True
            profile.as_video_stream_profile.return_value.get_intrinsics.return_value = SimpleNamespace(
                width=640, height=480, fx=383.5, fy=383.5, ppx=320, ppy=240, coeffs=[], model="test"
            )
            profiles.append(profile)
        depth.is_depth_sensor.return_value = True
        color.is_depth_sensor.return_value = False
        depth.as_depth_sensor.return_value.get_depth_scale.return_value = 0.001
        frame = Mock()
        frame.get_frame_timestamp_domain.return_value = "global"
        frame_queue = Mock()
        frame_queue.try_wait_for_frame.return_value = (True, frame)
        device = Mock()
        rs = SimpleNamespace(
            option=SimpleNamespace(global_time_enabled="global"),
            camera_info=SimpleNamespace(serial_number="serial", name="name", firmware_version="fw", physical_port="port"),
            stream=SimpleNamespace(depth="depth", color="color", accel="accel", gyro="gyro"),
            frame_queue=Mock(return_value=frame_queue),
            timestamp_domain=SimpleNamespace(global_time="global"),
        )
        clock = Mock()
        clock.monotonic.side_effect = iter(range(100))
        api = load_api(
            names={"capture", "DepthStartupError", "CameraBusyError"},
            rs=rs,
            queue=queue,
            sys=sys,
            importlib=SimpleNamespace(metadata=SimpleNamespace(version=Mock(return_value="test"))),
            time=clock,
            camera_video_nodes=Mock(return_value=[]),
            video_hub_running=Mock(return_value=False),
            wait_for_camera_release=Mock(),
            open_camera_sensors=Mock(return_value=[depth, color]),
            close_camera_sensors=Mock(return_value=[]),
            zmq=SimpleNamespace(Context=Mock(return_value=Mock()), PUB=1, SNDHWM=2, LINGER=3),
            threading=SimpleNamespace(Thread=Mock(), Lock=threading.Lock),
            signal=SimpleNamespace(SIGINT=2, SIGTERM=15, signal=Mock()),
            RecordingServer=Mock(),
        )
        args = SimpleNamespace(
            if_free=False,
            raw_bind="raw",
            history_bind="history",
            color_bind="color",
            imu_bind="imu",
            frame_id_start=0,
            width=640,
            height=480,
            fps=60,
        )
        prepared = (Mock(), device, [], [(depth, [profiles[0]]), (color, [profiles[1]])])
        return api, args, prepared

    def test_streaming_message_only_after_capture_is_ready(self):
        api, args, prepared = self.capture_api()
        events = []
        api["RecordingServer"].side_effect = lambda *args: events.append("ready") or Mock()
        api["print"].side_effect = lambda message, **kwargs: events.append(message)
        api["capture"](args, prepared)
        self.assertEqual(events[0], "ready")
        self.assertTrue(events[1].startswith("Streaming"))

    def test_if_free_preserves_native_capture_and_checks_the_selected_nodes(self):
        api, args, prepared = self.capture_api()
        args.if_free = True
        nodes = [Path("/dev/video4")]
        api["camera_video_nodes"].return_value = nodes
        api["video_hub_running"].return_value = True
        with self.assertRaisesRegex(api["CameraBusyError"], "/dev/video4"):
            api["capture"](args, prepared)
        api["video_hub_running"].assert_called_once_with(video_nodes=nodes)
        api["wait_for_camera_release"].assert_not_called()
        api["open_camera_sensors"].assert_not_called()

    def test_if_free_with_no_matching_native_user_opens_camera(self):
        api, args, prepared = self.capture_api()
        args.if_free = True
        api["capture"](args, prepared)
        api["open_camera_sensors"].assert_called_once()
        api["RecordingServer"].assert_called_once()
        for sensor, _ in prepared[3]:
            sensor.set_option.assert_called_once_with("global", 1)

    def test_if_free_leaves_sensor_settings_untouched_on_sdk_contention(self):
        api, args, prepared = self.capture_api()
        args.if_free = True
        api["open_camera_sensors"].side_effect = api["CameraBusyError"]("kernel holder")
        with self.assertRaises(api["CameraBusyError"]):
            api["capture"](args, prepared)
        for sensor, _ in prepared[3]:
            sensor.set_option.assert_not_called()
            sensor.start.assert_not_called()

    def test_cleanup_failure_after_busy_open_remains_fatal(self):
        api, args, prepared = self.capture_api()
        busy = api["CameraBusyError"]("busy exhausted")
        api["open_camera_sensors"].side_effect = busy
        api["close_camera_sensors"].return_value = ["test cleanup failure"]
        with self.assertRaisesRegex(RuntimeError, "Camera cleanup failed") as raised:
            api["capture"](args, prepared)
        self.assertIs(type(raised.exception), RuntimeError)
        self.assertIs(raised.exception.__cause__, busy)

    def test_open_error_never_prints_success_and_still_cleans_up(self):
        api, args, prepared = self.capture_api()
        api["open_camera_sensors"].side_effect = RuntimeError("busy exhausted")
        with self.assertRaisesRegex(RuntimeError, "busy exhausted"):
            api["capture"](args, prepared)
        api["RecordingServer"].assert_not_called()
        self.assertFalse(any(call.args[0].startswith("Streaming") for call in api["print"].call_args_list))
        api["close_camera_sensors"].assert_called_once_with([], [])
        api["zmq"].Context.return_value.term.assert_called_once()

    def test_cleanup_error_does_not_mask_capture_error(self):
        api, args, prepared = self.capture_api()
        api["open_camera_sensors"].side_effect = RuntimeError("busy exhausted")
        api["close_camera_sensors"].return_value = ["test cleanup failed"]
        with self.assertRaisesRegex(RuntimeError, "busy exhausted"):
            api["capture"](args, prepared)
        self.assertIn("cleanup failed", api["print"].call_args.args[0])

    def test_cancellation_at_depth_deadline_does_not_trigger_recovery_error(self):
        api, args, prepared = self.capture_api()
        api["time"].monotonic.side_effect = [0, 11]

        def cancelled_wait(**kwargs):
            handler = api["signal"].signal.call_args_list[-1].args[1]
            handler(api["signal"].SIGTERM, None)
            return False, None

        api["rs"].frame_queue.return_value.try_wait_for_frame.side_effect = cancelled_wait
        api["capture"](args, prepared)
        api["RecordingServer"].assert_not_called()
        api["close_camera_sensors"].assert_called_once()

    def test_cancellation_during_cleanup_marks_startup_error(self):
        api, args, prepared = self.capture_api()
        api["rs"].frame_queue.return_value.try_wait_for_frame.return_value = (False, None)

        def cancelled_cleanup(*unused):
            handler = api["signal"].signal.call_args_list[-1].args[1]
            handler(api["signal"].SIGTERM, None)
            return []

        api["close_camera_sensors"].side_effect = cancelled_cleanup
        with self.assertRaises(api["DepthStartupError"]) as raised:
            api["capture"](args, prepared)
        self.assertTrue(raised.exception.cancelled)

    def test_startup_timeout_identifies_absent_depth_frames(self):
        api, args, prepared = self.capture_api()
        api["rs"].frame_queue.return_value.try_wait_for_frame.return_value = (False, None)
        with self.assertRaises(api["DepthStartupError"]) as raised:
            api["capture"](args, prepared)
        error = raised.exception
        self.assertTrue(error.no_depth_frames)
        self.assertFalse(error.cleanup_failed)
        self.assertIn("no depth frames received", str(error))
        self.assertIn("'depth': 0", str(error))
        self.assertIn("depth_domains={}", str(error))
        api["RecordingServer"].assert_not_called()
        sensors = [sensor for sensor, _ in prepared[3]]
        api["close_camera_sensors"].assert_called_once_with(sensors, sensors)

    def test_received_depth_with_wrong_clock_is_distinct_from_no_frames(self):
        api, args, prepared = self.capture_api()
        frame = Mock()
        frame.get_profile.return_value.stream_type.return_value = "depth"
        frame.get_frame_timestamp_domain.return_value = "hardware_clock"
        api["rs"].frame_queue.return_value.try_wait_for_frame.return_value = (True, frame)
        prepared[3][0][0].start.side_effect = lambda callback: callback(frame)
        with self.assertRaises(api["DepthStartupError"]) as raised:
            api["capture"](args, prepared)
        error = raised.exception
        self.assertFalse(error.no_depth_frames)
        self.assertIn("no usable global-time depth frame", str(error))
        self.assertIn("'depth': 1", str(error))
        self.assertIn("depth_domains={'hardware_clock': 1}", str(error))
        api["RecordingServer"].assert_not_called()

    def test_incomplete_cleanup_marks_startup_failure_before_recovery(self):
        api, args, prepared = self.capture_api()
        api["rs"].frame_queue.return_value.try_wait_for_frame.return_value = (False, None)
        api["close_camera_sensors"].return_value = ["sensor.close: device remained busy"]
        with self.assertRaises(api["DepthStartupError"]) as raised:
            api["capture"](args, prepared)
        self.assertTrue(raised.exception.no_depth_frames)
        self.assertTrue(raised.exception.cleanup_failed)
        self.assertIn("sensor.close: device remained busy", api["print"].call_args.args[0])


if __name__ == "__main__":
    unittest.main()
