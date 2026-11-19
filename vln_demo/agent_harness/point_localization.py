"""Triangulate a named image point from calibrated, pose-tagged robot_observe frames."""
from __future__ import annotations

import math

import numpy as np
from .arm_kinematics import quat_matrix
from .camera_timing import DEFAULT_CALIBRATION, read_document


CAMERAS = {"phone": "phone", "phone_hd": "phone", "pocket4": "pocket4", "pocket4_hd": "pocket4"}
MAX_POSE_OFFSET_MS = 150
MAX_PAIR_SKEW_S = 0.10
MIN_ANGLE_DEG = 3.0


class PointError(ValueError):
    def __init__(self, code, hint):
        super().__init__(hint)
        self.code = code


def vector(value, shape):
    result = np.asarray(value, dtype=float)
    if result.shape != shape or not np.isfinite(result).all():
        raise ValueError("invalid shape or non-finite calibration data")
    return result


def positive(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError("calibration error bounds must be positive")
    return value


def rotation_matrix(value):
    rotation = vector(value, (3, 3))
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)
            or abs(np.linalg.det(rotation) - 1.0) > 1e-4):
        raise ValueError("expected a proper rotation matrix")
    return rotation


def measured_pose(record, stamp):
    if (not record or record.get("frame_id") != "g1_base_link" or record.get("stationary") is not True
            or type(record.get("stamp_ns")) is not int or abs(record["stamp_ns"] - stamp) > MAX_POSE_OFFSET_MS*1e6):
        raise PointError("full_odometry_unavailable", "等机器人站稳，取得与图像同步的六维雷达里程计后重拍。")
    q = vector(record["quaternion_wxyz"], (4,))
    if abs(float(q @ q) - 1) > .001:
        raise PointError("full_odometry_unavailable", "里程计的三维姿态无效，请重新观察。")
    return vector(record["xyz_m"], (3,)), quat_matrix(q)


class NavigationReference:
    """Surveyed lidar reference in the pelvis at one known waist configuration."""
    def __init__(self, data):
        if data.get("frame_id") != "g1_base_link" or data.get("rigid_mount") != "torso":
            raise ValueError("requires the lidar and cameras mounted to the same rigid torso assembly")
        self.rotation = rotation_matrix(data["body_from_reference_rotation"])
        self.center = vector(data["reference_center_body_m"], (3,))
        self.waist = vector(data["calibration_waist_rad"], (3,))
        self.error_m = positive(data["error_m"])
        self.error_rad = math.radians(positive(data["error_deg"]))
        coordinates = []
        for point in data["validation_points"]:
            ref = vector(point["reference_m"], (3,))
            body = vector(point["body_m"], (3,))
            if np.linalg.norm(self.center + self.rotation @ ref - body) > self.error_m:
                raise ValueError("independent navigation reference landmark exceeds error_m")
            coordinates.append(ref)
        if len(coordinates) < 3 or np.linalg.matrix_rank(np.asarray(coordinates) - coordinates[0]) < 2:
            raise ValueError("survey at least three noncollinear navigation reference check points")


class CameraProfile:
    """Validated pinhole + Brown-Conrady intrinsics and camera-to-pelvis transform."""
    def __init__(self, data, frame, *, check_view=True):
        self.identifier = data["id"]
        self.frame_id = data["frame_id"]
        if not self.identifier or not self.frame_id:
            raise ValueError("camera identity missing")
        self.size = vector(data["jpeg_size"], (2,))
        if (not np.array_equal(self.size, [frame.get("jpeg_width"), frame.get("jpeg_height")])
                or self.frame_id != frame.get("frame_id")):
            raise PointError("camera_profile_mismatch", "选用与实际 JPEG 分辨率、图像 frame_id 和镜头设置相同的标定。")
        self.fx, self.fy, self.cx, self.cy = vector(data["intrinsics"], (4,))
        if (min(self.fx, self.fy) <= 0 or not (0 <= self.cx < self.size[0] and 0 <= self.cy < self.size[1])):
            raise ValueError("invalid camera intrinsics")
        self.dist = vector(data["distortion"], (5,))
        self.rotation = rotation_matrix(data["body_from_optical_rotation"])
        self.center = vector(data["optical_center_body_m"], (3,))
        self.pose_error_m = positive(data["pose_error_m"])
        self.pose_error_rad = math.radians(positive(data["pose_error_deg"]))
        self.pixel_error = positive(data["pixel_error_px"])
        # Test against independently surveyed points, not just a user-set "calibrated" flag.
        checks = data["validation_points"]
        if not isinstance(checks, list) or len(checks) < 4:
            raise ValueError("provide four or more independent validation landmarks")
        sample_pixels = []
        for check in checks:
            observed = vector(check["pixel"], (2,))
            predicted = self.project_body(vector(check["body_m"], (3,)))
            if np.any(observed < 0) or np.any(observed >= self.size) or np.linalg.norm(observed - predicted) > self.pixel_error:
                raise ValueError("validation landmark does not reproject within pixel_error_px")
            sample_pixels.append(observed)
        if np.linalg.matrix_rank(np.asarray(sample_pixels) - sample_pixels[0]) < 2:
            raise ValueError("validation landmarks are collinear")
        if CAMERAS[frame["source"]] == "pocket4":
            self.validate_gimbal(data["gimbal"], frame if check_view else None)

    def validate_gimbal(self, setup, frame):
        up = vector(setup["up_in_navigation_reference"], (3,))
        if (setup.get("zoom_source") not in ("digital", "device") or abs(np.linalg.norm(up)-1.) > .001
                or not all(math.isfinite(float(setup[k])) for k in ("pan_deg", "tilt_deg"))):
            raise ValueError("invalid gimbal zoom source, gravity-up direction or calibrated view")
        tilt_tolerance = math.radians(positive(setup["base_tilt_tolerance_deg"]))
        self.pose_error_rad += (math.radians(positive(setup["angle_tolerance_deg"])) * 2 + tilt_tolerance
                                + positive(setup["zoom_tolerance"]) / positive(setup["zoom_ratio"]))
        if frame is None:
            return
        state = frame.get("gimbal") or {}
        stamp = state.get("stamp_ns", 0)
        if (not state.get("ok") or type(stamp) is not int or any(abs(t - stamp) > MAX_PAIR_SKEW_S * 1e9
               for t in (frame["exposure_earliest_ns"], frame["exposure_latest_ns"]))):
            raise PointError("gimbal_state_unsynchronized", "云台停稳在已标定角度和焦距后重新取图。")
        if state.get("zoom_source") != setup["zoom_source"]:
            raise PointError("gimbal_view_uncalibrated", "变焦实现与标定时不同，需恢复相同设置后重拍。")
        mid = (frame["exposure_earliest_ns"] + frame["exposure_latest_ns"]) // 2
        _, nav = measured_pose(frame["robot_pose"]["navigation_reference"], mid)
        change_rad = math.acos(float(np.clip((nav @ up)[2] / np.linalg.norm(up), -1, 1)))
        if change_rad > tilt_tolerance:
            raise PointError("gimbal_view_uncalibrated", "云台稳定器的底座倾斜超出实测标定范围，调回标定站姿后重新拍摄。")
        for key in ("pan_deg", "tilt_deg", "zoom_ratio"):
            diff = float(state[key]) - float(setup[key])
            tolerance = positive(setup["angle_tolerance_deg" if key != "zoom_ratio" else "zoom_tolerance"])
            if not math.isfinite(diff) or abs(diff) > tolerance:
                raise PointError("gimbal_view_uncalibrated", "回到此 Pocket 4 标定档指定的水平、俯仰和变焦后重新取图。")

    def distort(self, xy):
        x, y = xy
        k1, k2, p1, p2, k3 = self.dist
        r2 = x*x + y*y
        radial = 1 + r2 * (k1 + r2 * (k2 + r2*k3))
        return np.array([x*radial + 2*p1*x*y + p2*(r2 + 2*x*x),
                         y*radial + p1*(r2 + 2*y*y) + 2*p2*x*y])

    def project_body(self, body):
        x, y, z = self.rotation.T @ (body - self.center)
        if z <= 0:
            raise ValueError("validation or target point behind camera")
        dx, dy = self.distort([x/z, y/z])
        return np.array([self.cx + self.fx*dx, self.cy + self.fy*dy])

    def direction_body(self, pixel):
        if np.any(pixel < 0) or np.any(pixel >= self.size):
            raise PointError("pixel_out_of_bounds", "按本帧 jpeg_width 和 jpeg_height 填写原始像素坐标。")
        distorted = (pixel - [self.cx, self.cy]) / [self.fx, self.fy]
        xy = distorted.copy()
        for _ in range(20):
            residual = distorted - self.distort(xy)
            if not np.isfinite(residual).all():
                break
            if np.linalg.norm(residual) < 1e-8:
                ray = self.rotation @ np.r_[xy, 1.0]
                return ray / np.linalg.norm(ray)
            xy += residual
        raise PointError("invalid_camera_ray", "当前像素处的镜头畸变反解未收敛，请核对标定和像素。")

    def pixel_angle_error(self, pixel):
        # Differentiate the calibrated, undistorted unit ray at this particular
        # pixel; 1/f is only a small-angle approximation near the optical axis.
        offsets = []
        ray = self.direction_body(pixel)
        for axis in range(2):
            adjacent = pixel.copy()
            adjacent[axis] += 1. if pixel[axis] + 1 < self.size[axis] else -1.
            offsets.append(self.direction_body(adjacent) - ray)
        return (self.pixel_error + 2.) * float(np.linalg.norm(np.stack(offsets), ord=2))


def read_calibration():
    try:
        data = read_document()
    except FileNotFoundError:
        raise PointError("camera_calibration_missing", "需安装实测的相机到骨盆标定，见 vln_demo/POINT_LOCALIZATION.md。") from None
    if not data.get("profiles"):
        raise PointError("camera_calibration_missing", "需要实测的光学和雷达参考系标定，见 vln_demo/POINT_LOCALIZATION.md。")
    if data["version"] != 1 or not isinstance(data["profiles"], dict):
        raise ValueError("expected version 1 camera profiles")
    return data["profiles"], NavigationReference(data["navigation_reference"])


def localize(frames, views, point_kind, state, now_ns, arm, model):
    # Arm ownership may inhibit walking while lidar odometry remains valid.
    localization_ok = state.get("lidar_available") or state.get("lidar_reason") == "paused_or_takeover"
    health = state.get("health") or {}
    if (not state.get("ok") or not localization_ok or state.get("fresh") is False
            or health.get("odometry") is False or health.get("lio") is False or state.get("frame_id") != "map"):
        raise PointError("localization_unavailable", "等雷达定位就绪，站稳后从两个视角重新观察。")
    session = state.get("map_session_id")
    pose_stamp = state.get("pose_stamp_ns", 0)
    if not session or not -0.05 <= (now_ns - pose_stamp) / 1e9 <= 0.5:
        raise PointError("body_pose_stale", "当前机身定位过期，请站稳并检查雷达定位。")
    current = state.get("navigation_reference")
    current_xyz, current_rotation = measured_pose(current, now_ns)
    observations = []
    for view in views:
        frame = frames.get(view["image_id"])
        if frame is None:
            raise PointError("unknown_image_id", "用当前连接重新调用 robot_observe，从返回的同一张 JPEG 取 image_id 和像素。")
        source = frame["source"]
        stamp = frame.get("stamp_ns", 0)
        if not -0.05 <= (now_ns - frame.get("exposure_earliest_ns", stamp)) / 1e9 <= (15 if point_kind == "held_fingertip" else 120):
            raise PointError("image_expired", "重新获取同一静止目标的近期画面，并核对目标仍在原位。")
        pose = frame.get("robot_pose") or {}
        if (not pose.get("available") or pose.get("map_session_id") != session
                or not pose.get("measured_stamp") or abs(pose.get("offset_from_image_ms", math.inf)) > MAX_POSE_OFFSET_MS):
            raise PointError("image_pose_unavailable", "需同一地图会话中带同步实测定位的画面，站稳后重新取图。")
        if not pose.get("stationary_at_capture"):
            raise PointError("camera_base_not_settled", "拍摄前让底盘站稳，等连续定位样本稳定后重新取图。")
        if frame.get("stamp_valid_at_observation") is not True:
            raise PointError("image_stamp_unverified", "图像捕获时间过旧或缺失，重新采集。")
        observations.append((frame, pose, vector([view["u"], view["v"]], (2,))))
    profiles, reference = read_calibration()
    intervals = [(f.get("exposure_earliest_ns"), f.get("exposure_latest_ns")) for f, _, _ in observations]
    if not all(type(a) is int and type(b) is int and 0 < a <= b <= f["stamp_ns"]
               for (a, b), (f, _, _) in zip(intervals, observations)):
        raise PointError("camera_timing_uncalibrated", "需要实测该图源从曝光到主机打戳的时延范围，然后重新取图。")
    stamps = [frame["stamp_ns"] for frame, _, _ in observations]
    cameras = [CAMERAS[frame["source"]] for frame, _, _ in observations]
    if len(set(zip(cameras, stamps))) != len(observations):
        raise PointError("duplicate_camera_frame", "同一相机的普通图和高清图不能充当两个独立视角。")
    if point_kind == "held_fingertip" and (len(set(cameras)) < 2
            or max(b for _, b in intervals)-min(a for a, _ in intervals) > MAX_PAIR_SKEW_S*1e9):
        raise PointError("synchronized_views_required", "保持手臂和底盘静止，同次用两台不同且已标定的相机拍摄指尖。")

    age = arm.get("joint_state_age_s")
    series = arm.get("previous_waist_feedback") or {}
    before = series.get("sample_wall_interval_ns", ())
    after = arm.get("sample_wall_interval_ns", ())
    if (not isinstance(age, (int, float)) or not 0 <= age <= .15 or model is None or
            len(before) != 2 or len(after) != 2 or after[0] - before[1] < 50_000_000
            or after[1] - before[0] > 600_000_000
            or not before[1]-30_000_000 <= current["stamp_ns"] <= after[0]+30_000_000
            or any(abs(int(t) - current["stamp_ns"]) > 150_000_000 for t in after)):
        raise PointError("waist_feedback_unavailable", "需要与当前雷达位姿同期的三轴腰部实测反馈；保持站稳后重新定位。")
    try:
        waist = vector(arm["q"][:3], (3,))
        waist_motion = float(np.sum(np.abs(waist - vector(series["q"][:3], (3,)))))
    except (TypeError, KeyError, ValueError):
        raise PointError("waist_feedback_unavailable", "缺少三轴腰部实际角度，请核对手臂状态。") from None
    if waist_motion > math.radians(1.):
        raise PointError("waist_not_settled", "定位期间腰关节仍在转动，站稳后重新定位。")
    # The lidar and optical mounts move together on the torso. This virtual frame
    # follows the torso and coincides with the pelvis only at calibration_waist.
    origins, rotations, centers, rays, calibrations = [], [], [], [], []
    for (frame, pose, pixel), (first, last) in zip(observations, intervals):
        if frame["source"] not in profiles:
            raise PointError("camera_profile_missing", "当前图源缺少标定档，请改用已标定图源或完成该图源标定。")
        profile = CameraProfile(profiles[frame["source"]], frame)
        nav_xyz, nav_rotation = measured_pose(pose.get("navigation_reference"), (first + last)//2)
        rotation = nav_rotation @ reference.rotation.T
        origin = nav_xyz - rotation @ reference.center
        origins.append(origin)
        rotations.append(rotation)
        centers.append(origin + rotation @ profile.center)
        rays.append(rotation @ profile.direction_body(pixel))
        calibrations.append(profile)

    centers, rays = np.asarray(centers), np.asarray(rays)
    # Each ray constrains the two directions perpendicular to its optical line.
    projectors = np.eye(3) - rays[:, :, None] * rays[:, None, :]
    design = projectors.reshape(-1, 3)
    rhs = np.einsum("nij,nj->ni", projectors, centers).ravel()
    point, _, rank, singular = np.linalg.lstsq(design, rhs, rcond=None)
    cosines = np.clip(np.abs(rays @ rays.T), 0, 1)
    angle_deg = math.degrees(math.acos(float(np.min(cosines))))
    if rank < 3 or angle_deg < MIN_ANGLE_DEG:
        raise PointError("insufficient_parallax", "静止目标需有横向基线的独立视角，仅转云台或原地变焦不足以测距。")

    offsets = point - centers
    ranges = np.sum(offsets * rays, axis=1)
    if min(ranges) <= 0:
        raise PointError("rays_do_not_intersect_in_front", "核对各图标记的是同一物点，并检查相机标定。")
    errors_px, error_m = [], []
    for i, ((_, pose, pixel), profile) in enumerate(zip(observations, calibrations)):
        origin, rotation = origins[i], rotations[i]
        observed_error = float(np.linalg.norm(profile.project_body(rotation.T @ (point-origin)) - pixel))
        if observed_error > profile.pixel_error + 2:
            raise PointError("inconsistent_views", "各图标记的同名点不一致或目标已动，请重新选点。")
        errors_px.append(round(observed_error, 2))
        nav = pose["navigation_reference"]
        nav_angle = nav.get("observed_rotation_rad", math.radians(1)) + reference.error_rad
        angular = profile.pixel_angle_error(pixel) + profile.pose_error_rad + nav_angle
        lever_arm = np.linalg.norm(profile.center - reference.center)
        error_m.append(profile.pose_error_m + reference.error_m + nav.get("observed_displacement_m", .012)
                       + lever_arm*nav_angle + ranges[i] * angular)
    # Linearized sensitivity of the ray intersection to measured per-view error.
    ref_point = current_rotation.T @ (point - current_xyz)
    at_calibration_waist = reference.center + reference.rotation @ ref_point
    cal_rotation, cal_origin = model.torso(reference.waist)
    live_rotation, live_origin = model.torso(waist)
    body = live_origin + live_rotation @ cal_rotation.T @ (at_calibration_waist - cal_origin)
    current_angle = current.get("observed_rotation_rad", math.radians(1)) + reference.error_rad
    uncertainty = (np.linalg.norm(error_m) / singular[-1] + reference.error_m + current.get("observed_displacement_m", .012)
                   + max(p.pose_error_m for p in calibrations)
                   + np.linalg.norm(ref_point) * (current_angle + max(p.pose_error_rad for p in calibrations))
                   + np.linalg.norm(at_calibration_waist-cal_origin) * waist_motion)
    return {"ok": True, "frame": "body", "position_body_m": body.round(5).tolist(),
            "map_session_id": session, "body_pose": state["pose"], "body_pose_stamp_ns": pose_stamp,
            "reference_pose": current, "measured_waist_rad": waist.tolist(),
            "point_kind": point_kind, "views": list(views), "host_stamps_ns": stamps,
            "exposure_intervals_ns": intervals,
            "quality": {"uncertainty_m": round(float(uncertainty), 5), "type": "linearized_estimate",
                        "max_ray_angle_deg": round(angle_deg, 2), "reprojection_error_px": errors_px,
                        "calibration_ids": [p.identifier for p in calibrations]},
            "assumptions": "目标和相机支架在取图时稳定，站姿和相机设置在实测标定范围内。结果只估计几何位置。"}
