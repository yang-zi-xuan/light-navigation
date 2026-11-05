"""Validate camera mode selection without opening hardware or starting services."""

import ast
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

SCRIPT = Path(__file__).with_name("stream_depth_history.py")
STREAM = SimpleNamespace(depth="depth", color="color", accel="accel", gyro="gyro")
FORMAT = SimpleNamespace(z16="z16", rgb8="rgb8", motion_xyz32f="motion_xyz32f")
INFO = SimpleNamespace(name="name", serial_number="serial", usb_type_descriptor="usb")
DESIRED = {
    STREAM.depth: (FORMAT.z16, 60, (640, 480)),
    STREAM.color: (FORMAT.rgb8, 30, (848, 480)),
    STREAM.accel: (FORMAT.motion_xyz32f, 200, None),
    STREAM.gyro: (FORMAT.motion_xyz32f, 400, None),
}


def profile(stream, fps, size=None, fmt=None):
    value = Mock()
    value.stream_type.return_value = stream
    value.format.return_value = fmt or DESIRED[stream][0]
    value.fps.return_value = fps
    value.is_video_stream_profile.return_value = size is not None
    if size:
        value.as_video_stream_profile.return_value = value
        value.width.return_value, value.height.return_value = size
    return value


def device_for(profiles, usb="3.2"):
    device = Mock()
    device.get_info.side_effect = {
        INFO.name: "Intel RealSense D435I",
        INFO.serial_number: "test",
        INFO.usb_type_descriptor: usb,
    }.__getitem__
    device.supports.side_effect = lambda info: info != INFO.usb_type_descriptor or usb is not None
    sensors = []
    for stream in (STREAM.depth, STREAM.color, STREAM.accel):
        sensor = Mock()
        streams = (STREAM.accel, STREAM.gyro) if stream == STREAM.accel else (stream,)
        sensor.get_stream_profiles.return_value = [p for p in profiles if p.stream_type() in streams]
        sensors.append(sensor)
    device.query_sensors.return_value = sensors
    return device


def selection_api(device=None):
    tree = ast.parse(SCRIPT.read_text(encoding="utf-8"))
    tree.body = [
        node
        for node in tree.body
        if isinstance(node, ast.FunctionDef)
        and node.name in {"profile_description", "select_profiles", "prepare_capture"}
    ]
    context = Mock()
    context.query_devices.return_value = [device] if device is not None else []
    namespace = {
        "rs": SimpleNamespace(stream=STREAM, format=FORMAT, camera_info=INFO, context=Mock(return_value=context)),
        "load_policy_config": Mock(return_value={"camera": {"raw_size": [640, 480], "stream_fps": 60}}),
    }
    exec(compile(tree, str(SCRIPT), "exec"), namespace)
    return namespace


def required_profiles():
    return [profile(stream, fps, size) for stream, (_, fps, size) in DESIRED.items()]


class ProfileSelectionTests(unittest.TestCase):
    def test_supported_profiles_are_selected_exactly_without_opening_sensors(self):
        required = required_profiles()
        device = device_for([profile(STREAM.depth, 30, (640, 480)), profile(STREAM.color, 30, (640, 480))] + required)
        selected, groups = selection_api()["select_profiles"](device, DESIRED)
        self.assertEqual(selected, required)
        self.assertEqual(len(groups), 3)
        for sensor in device.query_sensors.return_value:
            sensor.open.assert_not_called()
            sensor.start.assert_not_called()
            sensor.set_option.assert_not_called()

    def test_usb2_reports_both_missing_video_modes_and_does_not_reduce_depth_rate(self):
        device = device_for(
            [
                profile(STREAM.depth, 30, (640, 480)),
                profile(STREAM.depth, 60, (480, 270)),
                profile(STREAM.color, 30, (640, 480)),
            ]
            + required_profiles()[2:],
            usb="2.1",
        )
        with self.assertRaises(RuntimeError) as raised:
            selection_api()["select_profiles"](device, DESIRED)
        message = str(raised.exception)
        for expected in (
            "USB 2.1",
            "depth: requested z16 640x480@60",
            "640x480@30",
            "480x270@60",
            "color: requested rgb8 848x480@30",
            "USB 3.x",
        ):
            self.assertIn(expected, message)
        self.assertNotIn("accel: requested", message)
        self.assertNotIn("gyro: requested", message)
        for sensor in device.query_sensors.return_value:
            sensor.open.assert_not_called()

    def test_missing_motion_sensor_remains_an_explicit_failure(self):
        device = device_for(required_profiles()[:2])
        with self.assertRaises(RuntimeError) as raised:
            selection_api()["select_profiles"](device, DESIRED)
        self.assertIn("accel: requested motion_xyz32f 200 Hz; supported motion_xyz32f: none", str(raised.exception))
        self.assertIn("gyro: requested motion_xyz32f 400 Hz", str(raised.exception))
        self.assertNotIn("USB 2.x connection", str(raised.exception))

    def test_matching_size_and_rate_with_wrong_format_is_not_accepted(self):
        device = device_for([profile(STREAM.depth, 60, (640, 480), fmt="disparity32")] + required_profiles()[1:])
        with self.assertRaisesRegex(RuntimeError, "depth: requested z16 640x480@60; supported z16: none"):
            selection_api()["select_profiles"](device, DESIRED)

    def test_missing_usb_descriptor_does_not_hide_missing_profiles(self):
        device = device_for(required_profiles()[1:], usb=None)
        with self.assertRaisesRegex(RuntimeError, "USB unknown"):
            selection_api()["select_profiles"](device, DESIRED)

    def test_preparation_uses_resolved_policy_config_and_retains_context(self):
        device = device_for(required_profiles())
        api = selection_api(device)
        args = SimpleNamespace(
            config="test.yaml", width=848, height=480, fps=30, color_bind="", imu_bind="", serial=None
        )
        context, actual_device, selected, groups = api["prepare_capture"](args)
        self.assertIs(context, api["rs"].context.return_value)
        self.assertIs(actual_device, device)
        self.assertEqual((args.width, args.height, args.fps), (640, 480, 60))
        self.assertEqual(args.color_bind, "tcp://127.0.0.1:5558")
        self.assertEqual(args.imu_bind, "tcp://127.0.0.1:5560")
        self.assertEqual(len(selected), 4)
        self.assertEqual(len(groups), 3)

    def test_requested_serial_must_match(self):
        api = selection_api(device_for(required_profiles()))
        args = SimpleNamespace(
            config=None, width=640, height=480, fps=60, color_bind="", imu_bind="", serial="different-camera"
        )
        with self.assertRaisesRegex(RuntimeError, "Requested RealSense device not found"):
            api["prepare_capture"](args)


if __name__ == "__main__":
    unittest.main()
