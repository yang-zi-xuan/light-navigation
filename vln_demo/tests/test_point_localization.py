"""MCP-only calibrated point triangulation with simulated cameras and map poses."""
import json
import threading
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.arm_kinematics import ArmModel, rpy_matrix
from agent_harness.lidar_ros import LidarRosBridge


OPTICAL_TO_BODY = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
SOURCE_ID = {"phone": "phone_color", "pocket4": "head_camera"}


def render(point, center, origin, yaw, fx=450):
    relative = rpy_matrix([0, 0, yaw]).T @ (np.asarray(point) - origin) - center
    return [320 - fx * relative[1]/relative[0], 180 - fx * relative[2]/relative[0]]


def profile(camera):
    center = np.array([.09, -.08 if camera == "phone" else .14, .38])
    landmarks = [[.9, -.17, .32], [.9, .13, .52], [1.25, -.13, .53], [1.15, .12, .27]]
    return {"id": "synthetic-" + camera, "frame_id": SOURCE_ID[camera],
            "jpeg_size": [640, 360], "intrinsics": [450, 450, 320, 180], "distortion": [0]*5,
            "body_from_optical_rotation": OPTICAL_TO_BODY, "optical_center_body_m": center.tolist(),
            "pixel_error_px": 1.3, "pose_error_deg": .2, "pose_error_m": .003,
            "validation_points": [{"body_m": p, "pixel": render(p, center, np.zeros(3), 0)} for p in landmarks],
            "gimbal": {"pan_deg": 10, "tilt_deg": -10, "zoom_ratio": 1, "angle_tolerance_deg": .5,
                       "zoom_source": "device", "up_in_navigation_reference": [0., 0., 1.], "base_tilt_tolerance_deg": .5,
                       "zoom_tolerance": .01}}


def reference():
    return {"frame_id": "g1_base_link", "rigid_mount": "torso", "calibration_waist_rad": [0, 0, 0],
            "body_from_reference_rotation": np.eye(3).tolist(), "reference_center_body_m": [0, 0, 0],
            "error_m": .002, "error_deg": .25, "validation_points": [
                {"reference_m": p, "body_m": p} for p in [[0,0,0], [0,.20,0], [0,0,.20]]]}


class PointTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.now = time.time_ns()
        self.profiles = {name: profile(name) for name in SOURCE_ID}
        self.reference = reference()
        self.xyz_offset = np.zeros(3)
        self.pitch = 0.
        self.waist = [0., 0., 0.]
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "cameras.json"
        env = patch.dict("os.environ", {"LONGAN_POINT_CALIBRATION": str(self.path)})
        env.start()
        self.addCleanup(env.stop)
        self.write_profiles()
        self.pose = {"x": 0., "y": 0., "yaw": 0.}
        self.session = "map1"
        self.action_requests = []
        self.skew = 0
        self.runtime = RobotRuntime(request=self.bridge, controller="custom")

    def write_profiles(self):
        timing = {s: {"id": "test-timing", "frame_id": SOURCE_ID[s], "jpeg_size": [640, 360],
                      "delay_range_ms": [2, 22], "measured_delays_ms": [3, 12, 20]} for s in SOURCE_ID}
        self.path.write_text(json.dumps({"version": 1, "profiles": self.profiles,
                                        "timing_profiles": timing, "navigation_reference": self.reference}))

    def reference_pose(self, stamp):
        cy, sy = np.cos(self.pose["yaw"]/2), np.sin(self.pose["yaw"]/2)
        cp, sp = np.cos(self.pitch/2), np.sin(self.pitch/2)
        return {"frame_id": "g1_base_link", "stamp_ns": stamp, "stationary": True,
                "xyz_m": (np.array([self.pose["x"], self.pose["y"], 0.]) + self.xyz_offset).tolist(),
                "quaternion_wxyz": [cy*cp, -sy*sp, cy*sp, sy*cp]}

    def bridge(self, command, timeout_ms):
        if not isinstance(command, str):
            if command.get("op") == "archive_information":
                return {"ok": True}
            if command.get("op") == "lidar_state":
                stamp = time.time_ns()
                return {"ok": True, "fresh": True, "lidar_available": True, "frame_id": "map",
                        "navigation_reference": self.reference_pose(stamp),
                        "map_session_id": self.session, "pose_stamp_ns": stamp, "pose": self.pose.copy()}
            if command.get("op") == "arm_state":
                return {"arm": {"q": self.waist + [0.] * 14, "joint_state_age_s": .002}}
            self.action_requests.append(command)
            return {"ok": False}
        name = command.partition("_image")[0]
        stamp = time.time_ns() + self.skew
        return {"ok": True, "fresh": True, "jpeg_base64": "eA==", "frame_id": SOURCE_ID[name], "stamp_ns": stamp,
                "jpeg_width": 640, "jpeg_height": 360, "robot_pose": {**self.pose, "available": True,
                    "offset_from_image_ms": 4, "measured_stamp": True, "stationary_at_capture": True,
                    "map_session_id": self.session, "navigation_reference": self.reference_pose(stamp)},
                "gimbal": {"ok": True, "pan_deg": 10., "tilt_deg": -10., "zoom_ratio": 1., "zoom_source": "device",
                           "stamp_ns": stamp}}

    async def mark(self, camera="phone", point=(1.1, .13, .42)):
        result, images = await self.runtime.call("robot_observe", {"sources": [camera]})
        self.assertEqual(len(images), 1)
        frame = result["observations"][0]
        center = self.profiles[camera]["optical_center_body_m"]
        nav_origin = np.asarray(self.reference_pose(0)["xyz_m"])
        reference_point = rpy_matrix([0, self.pitch, self.pose["yaw"]]).T @ (np.asarray(point)-nav_origin)
        calibration_body = (np.asarray(self.reference["reference_center_body_m"])
                            + np.asarray(self.reference["body_from_reference_rotation"]) @ reference_point)
        pixel = render(calibration_body, center, np.zeros(3), 0)
        return {"image_id": frame["image_id"], "u": pixel[0], "v": pixel[1]}

    async def estimate(self, *views, kind="static_target"):
        data, images = await self.runtime.call("robot_locate_point", {"point_kind": kind, "views": list(views)})
        self.assertEqual(images, [])
        self.assertFalse(self.action_requests)
        return data

    async def test_new_connection_reads_two_phone_frames_returns_point_in_current_body(self):
        first = await self.mark()
        self.pose = {"x": .09, "y": -.16, "yaw": .10}
        second = await self.mark()
        expected = rpy_matrix([0, 0, .10]).T @ np.array([1.1-.09, .13+.16, .42])
        result = await self.estimate(first, second)
        self.assertTrue(result["ok"], result)
        np.testing.assert_allclose(result["position_body_m"], expected, atol=1e-5)
        self.assertGreater(result["quality"]["uncertainty_m"], 0)
        self.assertGreater(result["quality"]["max_ray_angle_deg"], 5)
        self.assertNotIn("jpeg_base64", json.dumps(result))
        self.assertEqual(self.runtime.point_frames[first["image_id"]]["jpeg_base64"], "eA==")

    async def test_parallax_session_pixels_and_calibration(self):
        first = await self.mark()
        second = await self.mark()
        self.assertEqual((await self.estimate(first, second))["error"], "insufficient_parallax")
        self.assertEqual((await self.estimate(first, first))["error"], "duplicate_camera_frame")
        self.assertEqual((await self.estimate(first, {**second, "u": 800}))["error"], "pixel_out_of_bounds")
        self.session = "after_lidar_restart"
        self.assertEqual((await self.estimate(first, second))["error"], "image_pose_unavailable")
        self.session = "map1"
        self.profiles["phone"]["validation_points"][0]["pixel"][0] += 10
        self.write_profiles()
        self.assertEqual((await self.estimate(first, second))["error"], "invalid_point_calibration")
        self.path.unlink()
        self.assertEqual((await self.estimate(first, second))["error"], "camera_calibration_missing")

    async def test_held_finger_requires_distinct_synchronized_calibrated_cameras(self):
        phone = await self.mark()
        other = await self.mark("pocket4")
        result = await self.estimate(phone, other, kind="held_fingertip")
        self.assertTrue(result["ok"], result)
        np.testing.assert_allclose(result["position_body_m"], [1.1, .13, .42], atol=1e-5)
        self.assertEqual((await self.estimate(phone, await self.mark(), kind="held_fingertip"))["error"],
                         "synchronized_views_required")
        f = self.runtime.point_frames[other["image_id"]]
        f["gimbal"]["pan_deg"] = 18
        self.assertEqual((await self.estimate(phone, other))["error"], "gimbal_view_uncalibrated")
        for key in ("stamp_ns", "exposure_earliest_ns", "exposure_latest_ns"):
            f[key] -= 200_000_000
        self.assertEqual((await self.estimate(phone, other, kind="held_fingertip"))["error"],
                         "synchronized_views_required")

    async def test_stale_fabricated_and_inconsistent_rays(self):
        first = await self.mark()
        self.pose["y"] = -.2
        second = await self.mark()
        self.assertEqual((await self.estimate(first, {**second, "v": second["v"]+30}))["error"], "inconsistent_views")
        self.assertEqual((await self.estimate(first, {**second, "image_id": "not_a_camera_frame"}))["error"],
                         "unknown_image_id")
        for key in ("stamp_ns", "exposure_earliest_ns", "exposure_latest_ns"):
            self.runtime.point_frames[first["image_id"]][key] -= 121_000_000_000
        self.assertEqual((await self.estimate(first, second))["error"], "image_expired")
        self.skew = -10_000_000_000
        data, _ = await self.runtime.call("robot_observe", {"sources": ["phone"]})
        self.assertNotIn("image_id", data["observations"][0])

    async def test_real_height_tilt_mount_and_live_waist_transform(self):
        # Asymmetric mount with a lever arm and a non-neutral surveyed waist.
        mount_rotation = rpy_matrix([.02, -.08, .04])
        mount_offset = np.array([.08, -.02, .09])
        self.reference.update(body_from_reference_rotation=mount_rotation.tolist(),
                              reference_center_body_m=mount_offset.tolist(), calibration_waist_rad=[.13, .03, .02])
        for point in self.reference["validation_points"]:
            point["body_m"] = (mount_offset + mount_rotation @ np.array(point["reference_m"])).tolist()
        self.write_profiles()
        point = np.array([1.05, .03, .55])
        first = await self.mark(point=point)
        self.pose.update(x=.05, y=-.2, yaw=.12)
        self.pitch = -.13
        self.xyz_offset[2] = .07
        second = await self.mark(point=point)
        self.waist = [-.22, .10, .09]
        result = await self.estimate(first, second)
        self.assertTrue(result["ok"], result)
        model = ArmModel.load()
        r0, o0 = model.torso(self.reference["calibration_waist_rad"])
        r1, o1 = model.torso(self.waist)
        in_ref = rpy_matrix([0, self.pitch, .12]).T @ (point - [.05, -.2, .07])
        expected = o1 + r1 @ r0.T @ (mount_offset + mount_rotation @ in_ref - o0)
        np.testing.assert_allclose(result["position_body_m"], expected, atol=1e-5)
        self.runtime.point_frames[first["image_id"]]["robot_pose"]["navigation_reference"] = None
        self.assertEqual((await self.estimate(first, second))["error"], "full_odometry_unavailable")

    async def test_timing_profile_is_independent_of_spatial_profile_and_source_age(self):
        profile_file = json.loads(self.path.read_text())
        timing = profile_file["timing_profiles"]
        self.path.write_text(json.dumps({"version": 1, "timing_profiles": timing}))
        a, b = await self.mark(), await self.mark("pocket4")
        f = self.runtime.point_frames[a["image_id"]]
        self.assertEqual(f["exposure_earliest_ns"], f["stamp_ns"] - 22_000_000)
        self.assertEqual(f["exposure_latest_ns"], f["stamp_ns"] - 2_000_000)
        self.assertEqual((await self.estimate(a, b))["error"], "camera_calibration_missing")
        del timing["phone"]
        self.path.write_text(json.dumps(profile_file))
        fresh = await self.mark()
        self.assertNotIn("exposure_earliest_ns", self.runtime.point_frames[fresh["image_id"]])
        self.assertEqual((await self.estimate(fresh, b))["error"], "camera_timing_uncalibrated")

    def test_full_odometry_rejects_unstable_vertical_rotation_and_different_map(self):
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        q = [1., 0., 0., 0.]
        base = self.now
        samples = [("s", base + t*1_000_000, [0., 0., 0.], q) for t in [-280, -180, -80, 20]]
        bridge.point_pose_history = samples.copy()
        self.assertTrue(bridge.point_pose_at(base, "s")["stationary"])
        self.assertIsNone(bridge.point_pose_at(base, "other"))
        bridge.point_pose_history[0] = ("s", samples[0][1], [0., 0., .04], q)
        self.assertFalse(bridge.point_pose_at(base, "s")["stationary"])
        bridge.point_pose_history[0] = ("s", samples[0][1], [0., 0., 0.], [np.cos(.03), 0., np.sin(.03), 0.])
        self.assertFalse(bridge.point_pose_at(base, "s")["stationary"])
