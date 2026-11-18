"""Forward kinematics of the G1 waist and arms, and the body volumes the arms stay out of.

All constants come from one file shared with the arm outlet process
(``navigation_bridge/config/g1_arm_model.json``, transcribed from the 29-DoF
model); the outlet repeats the clearance check on every trajectory it receives,
so both sides must sample and measure in exactly the same way.

Frame: the pelvis ("body frame" in the manual) — origin at the pelvis centre,
+x forward, +y left, +z up. A configuration is 17 joint angles in motor order:
waist yaw, roll, pitch, then seven joints of the left arm and seven of the right.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np

MODEL_PATH = (Path(__file__).resolve().parents[2]
              / "lidar_navigation/src/g1_navigation/navigation_bridge/config/g1_arm_model.json")
SIDES = ("left", "right")
WAIST, ARM = 3, 7
JOINTS = WAIST + 2 * ARM
# Index of the elbow joint and of the last joint (wrist yaw) within one arm.
ELBOW, WRIST = 3, 6
OTHER_ARM = "other_arm"


def quat_matrix(quat):
    w, x, y, z = (float(value) for value in quat)
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def axis_rotation(axis, angle):
    """Rotation by ``angle`` about a unit ``axis`` (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + s * k + (1 - c) * (k @ k)


def rpy_matrix(rpy):
    """Tool-to-body rotation for fixed body X/Y/Z roll, pitch and yaw in radians."""
    roll, pitch, yaw = rpy
    return (axis_rotation((0, 0, 1), yaw) @ axis_rotation((0, 1, 0), pitch)
            @ axis_rotation((1, 0, 0), roll))


def matrix_rpy(rotation):
    """Canonical fixed-axis RPY; at gimbal lock choose roll = 0."""
    horizontal = math.hypot(rotation[0, 0], rotation[1, 0])
    pitch = math.atan2(-rotation[2, 0], horizontal)
    if horizontal < 1e-10:
        return np.array([0.0, pitch, math.atan2(-rotation[0, 1], rotation[1, 1])])
    return np.array([math.atan2(rotation[2, 1], rotation[2, 2]), pitch,
                     math.atan2(rotation[1, 0], rotation[0, 0])])


def rotation_vector(rotation):
    """Principal SO(3) logarithm, including the small-angle and half-turn limits."""
    skew = np.array([rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0],
                     rotation[1, 0] - rotation[0, 1]]) / 2
    sine = float(np.linalg.norm(skew))
    cosine = (float(np.trace(rotation)) - 1) / 2
    angle = math.atan2(sine, cosine)
    if cosine < 0 and sine < 1e-6:
        # The symmetric part has a unique +1 eigenaxis even at an exact half turn.
        _, vectors = np.linalg.eigh((rotation + rotation.T) / 2)
        axis = vectors[:, -1]
        sign = axis @ skew if sine > 1e-14 else axis[np.argmax(np.abs(axis))]
        return (axis if sign >= 0 else -axis) * angle
    return skew * (angle / sine) if sine > 1e-12 else skew


def rotation_at_fraction(start, displacement, fraction):
    """Interpolate along a body-frame rotation vector, left-multiplied onto start."""
    angle = float(np.linalg.norm(displacement))
    if angle < 1e-12:
        return start
    return axis_rotation(displacement / angle, fraction * angle) @ start


def point_segment(point, a, b):
    """Distance from ``point`` to the segment a-b."""
    ab = b - a
    length2 = float(ab @ ab)
    t = 0.0 if length2 <= 1e-18 else min(1.0, max(0.0, float((point - a) @ ab) / length2))
    return float(np.linalg.norm(point - (a + t * ab)))


def point_box(point, low, high):
    """Distance from ``point`` to an axis-aligned box; negative depth when inside."""
    outside = np.maximum(np.maximum(low - point, point - high), 0.0)
    distance = float(np.linalg.norm(outside))
    if distance > 0.0:
        return distance
    return -float(np.min(np.minimum(point - low, high - point)))


def segment_samples(a, b, spacing):
    """Points along a-b, both ends included, no farther apart than ``spacing``."""
    count = max(1, int(math.ceil(float(np.linalg.norm(b - a)) / spacing - 1e-9)))
    return [a + (b - a) * (index / count) for index in range(count + 1)]


class ArmModel:
    def __init__(self, data, end_effector="rubber_hand"):
        if end_effector not in data["end_effectors"]:
            raise ValueError("unknown end effector: " + str(end_effector))
        self.data = data
        self.end_effector = end_effector
        self.motor_order = list(data["motor_order"])
        self.first_motor_index = int(data["first_motor_index"])
        if len(self.motor_order) != JOINTS:
            raise ValueError("arm model must list 17 joints")
        self.chains = {}
        for name in ("waist",) + SIDES:
            self.chains[name] = [(np.array(joint["pos"], dtype=float), quat_matrix(joint["quat"]),
                                  np.array(joint["axis"], dtype=float)) for joint in data["chains"][name]]
        order = [joint["joint"] for name in ("waist",) + SIDES for joint in data["chains"][name]]
        if order != self.motor_order:
            raise ValueError("arm model chains do not follow the motor order")
        ranges = [joint["range"] for name in ("waist",) + SIDES for joint in data["chains"][name]]
        margin = float(data["limits"]["joint_margin_rad"])
        self.lower = np.array([low for low, _ in ranges]) + margin
        self.upper = np.array([high for _, high in ranges]) - margin
        fallback_torques = [3.0 if i >= WAIST and (i - WAIST) % ARM >= 4 else 5.0 for i in range(JOINTS)]
        torques = data["control"].get("torque_limit_nm", fallback_torques)
        if (not isinstance(torques, list) or len(torques) != JOINTS
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in torques)):
            raise ValueError("arm model torque limits must be 17 finite positive numbers")
        self.torque_limits = np.asarray(torques, dtype=float)
        if (self.torque_limits.shape != (JOINTS,) or not np.all(np.isfinite(self.torque_limits))
                or np.any(self.torque_limits <= 0)):
            raise ValueError("arm model torque limits must be 17 finite positive numbers")
        reference_defaults = {'q_rad': 0.01, 'dq_rad_s': 0.05, 'tau_nm': 0.1, 'kp': 1e-4, 'kd': 1e-4}
        reference_limits = data['control'].get('integration_reference_change_limits', reference_defaults)
        if (not isinstance(reference_limits, dict) or set(reference_limits) != set(reference_defaults)
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0
                       for v in reference_limits.values())):
            raise ValueError('integration reference change limits must contain five finite positive numbers')
        self.integration_reference_limits = dict(reference_limits)
        for key in ('integration_body_leg_velocity_rad_s', 'integration_body_leg_displacement_rad',
                    'integration_body_roll_pitch_absolute_rad', 'integration_body_roll_pitch_change_rad',
                    'integration_body_gyro_norm_rad_s', 'integration_joint_velocity_violation_s'):
            if key not in data['control']:
                raise ValueError('arm model requires ' + key)
            value = data['control'][key]
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value <= 0):
                raise ValueError(key + ' must be a finite positive number')
            setattr(self, key, float(value))
        if self.integration_joint_velocity_violation_s > .5:
            raise ValueError('integration joint velocity violation duration must not exceed 0.5 s')
        self.integration_measured_collision_check = data['control'].get('integration_measured_collision_check', True)
        if not isinstance(self.integration_measured_collision_check, bool):
            raise ValueError('integration measured collision check must be boolean')
        tool = data["end_effectors"][end_effector]
        self.tool = np.array(tool["tool"], dtype=float)
        self.tip = np.array(tool["tip"], dtype=float)
        self.hand_radius = float(tool["radius"])
        self.hand_capsules = []
        if 'collision_capsules' in tool:
            capsules = tool['collision_capsules']
            if not isinstance(capsules, list) or not 1 <= len(capsules) <= 64:
                raise ValueError('hand collision capsules must contain 1 to 64 wrist-frame capsules')
            for item in capsules:
                if not isinstance(item, dict) or set(item) != {'a_m', 'b_m', 'radius_m'}:
                    raise ValueError('hand collision capsule must contain a_m, b_m, radius_m')
                endpoints = []
                for key in ('a_m', 'b_m'):
                    values = item[key]
                    if (not isinstance(values, list) or len(values) != 3
                            or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                                   for v in values)):
                        raise ValueError('hand collision capsule endpoint must contain three finite numbers')
                    endpoints.append(np.array(values, dtype=float))
                radius = item['radius_m']
                if (isinstance(radius, bool) or not isinstance(radius, (int, float))
                        or not math.isfinite(radius) or radius <= 0):
                    raise ValueError('hand collision capsule radius must be finite and positive')
                self.hand_capsules.append((*endpoints, float(radius)))
        self.forearm_radius = float(data["arm_capsules"]["forearm_radius"])
        self.forearm_start = float(data["arm_capsules"]["forearm_from_elbow_m"])
        self.margin = float(data["clearance_margin_m"])
        self.spacing = float(data["sample_spacing_m"])
        self.volumes = []
        for volume in data["keep_out"]:
            if volume["frame"] not in ("torso", "pelvis"):
                raise ValueError("unknown keep-out frame: " + str(volume["frame"]))
            if volume["shape"] == "capsule":
                a, b, radius = volume["a"], volume["b"], volume["radius"]
            elif volume["shape"] == "sphere":
                a, b, radius = volume["c"], volume["c"], volume["radius"]
            elif volume["shape"] == "box":
                a, b, radius = volume["min"], volume["max"], 0.0
            else:
                raise ValueError("unknown keep-out shape: " + str(volume["shape"]))
            self.volumes.append((volume["name"], volume["frame"] == "torso", volume["shape"],
                                 np.array(a, dtype=float), np.array(b, dtype=float), float(radius)))

    @classmethod
    def load(cls, end_effector="rubber_hand", path=None):
        with Path(path or MODEL_PATH).open(encoding="utf-8") as stream:
            return cls(json.load(stream), end_effector)

    # ---- configuration layout -------------------------------------------------
    @staticmethod
    def arm_slice(side):
        start = WAIST + (0 if side == "left" else ARM)
        return slice(start, start + ARM)

    def arm_limits(self, side):
        index = self.arm_slice(side)
        return self.lower[index], self.upper[index]

    def within_limits(self, q, tolerance=1e-9):
        q = np.asarray(q, dtype=float)
        return bool(np.all(q >= self.lower - tolerance) and np.all(q <= self.upper + tolerance))

    # ---- forward kinematics ---------------------------------------------------
    def torso(self, q):
        """Rotation and origin of the torso frame in the pelvis frame."""
        rotation, origin = np.eye(3), np.zeros(3)
        for (pos, fixed, axis), angle in zip(self.chains["waist"], q[:WAIST]):
            origin = origin + rotation @ pos
            rotation = rotation @ fixed @ axis_rotation(axis, float(angle))
        return rotation, origin

    def arm(self, q, side):
        """Joint origins, joint axes and hand points of one arm in the pelvis frame."""
        q = np.asarray(q, dtype=float)
        rotation, origin = self.torso(q)
        origins, axes = [], []
        for (pos, fixed, axis), angle in zip(self.chains[side], q[self.arm_slice(side)]):
            origin = origin + rotation @ pos
            rotation = rotation @ fixed
            origins.append(origin)
            axes.append(rotation @ axis)
            rotation = rotation @ axis_rotation(axis, float(angle))
        return {"origins": origins, "axes": axes, "rotation": rotation,
                "shoulder": origins[0], "elbow": origins[ELBOW], "wrist": origins[WRIST],
                "tool": origin + rotation @ self.tool, "tip": origin + rotation @ self.tip}

    def tool_position(self, q, side):
        return self.arm(q, side)["tool"]

    @staticmethod
    def arm_jacobian(arm):
        """d(tool position) / d(arm joint angles), 3 x 7, from one ``arm()`` result."""
        return np.column_stack([np.cross(axis, arm["tool"] - origin)
                                for axis, origin in zip(arm["axes"], arm["origins"])])

    @staticmethod
    def arm_pose_jacobian(arm):
        """Spatial velocity of the tool origin and its angular velocity, both in body axes."""
        return np.vstack((ArmModel.arm_jacobian(arm), np.asarray(arm["axes"]).T))

    def jacobian(self, q, side):
        return self.arm_jacobian(self.arm(q, side))

    # ---- clearance from the body ---------------------------------------------
    def capsules(self, q, side):
        """The forearm and wrist-local hand link envelopes: (start, end, radius)."""
        arm = self.arm(q, side)
        along = arm["wrist"] - arm["elbow"]
        length = float(np.linalg.norm(along))
        # The elbow itself rides against the side of the body; the checked part starts past it.
        start = arm["elbow"] + along * (min(self.forearm_start, length) / length if length > 1e-9 else 0.0)
        capsules = [(start, arm["wrist"], self.forearm_radius)]
        if self.hand_capsules:
            capsules.extend((arm['wrist'] + arm['rotation'] @ a,
                             arm['wrist'] + arm['rotation'] @ b, radius)
                            for a, b, radius in self.hand_capsules)
        else:
            capsules.append((arm["wrist"], arm["tip"], self.hand_radius))
        return capsules

    def clearances(self, q, side=None):
        """Smallest gap in metres between both forearms and hands and each volume.

        A negative value is how far inside (margin included) the arms are. The
        key ``other_arm`` is the gap between the two arms themselves.
        """
        if side is not None and side not in SIDES:
            raise ValueError("invalid clearance arm: " + str(side))
        selected = SIDES if side is None else (side,)
        q = np.asarray(q, dtype=float)
        torso_rotation, torso_origin = self.torso(q)
        capsules = {side: self.capsules(q, side) for side in SIDES}
        points, radii = {}, {}
        for side in SIDES:
            sampled = [(point, radius) for a, b, radius in capsules[side]
                       for point in segment_samples(a, b, self.spacing)]
            points[side] = np.array([point for point, _ in sampled])
            radii[side] = np.array([radius for _, radius in sampled])
        everything = np.vstack([points[side] for side in selected])
        reach = np.concatenate([radii[side] for side in selected]) + self.margin
        # Row vectors: (p - origin) @ R is R^T (p - origin), the point in the torso frame.
        in_torso = (everything - torso_origin) @ torso_rotation
        result = {}
        for name, torso_frame, shape, a, b, radius in self.volumes:
            local = in_torso if torso_frame else everything
            if shape == "box":
                outside = np.maximum(np.maximum(a - local, local - b), 0.0)
                distance = np.linalg.norm(outside, axis=1)
                depth = np.min(np.minimum(local - a, b - local), axis=1)
                gap = np.where(distance > 0.0, distance, -depth)
            else:
                gap = _points_segment(local, a, b) - radius
            result[name] = float(np.min(gap - reach))
        best = math.inf
        for side, other in (("left", "right"), ("right", "left")):
            for a, b, other_radius in capsules[other]:
                gap = _points_segment(points[side], a, b) - radii[side] - other_radius - self.margin
                best = min(best, float(np.min(gap)))
        result[OTHER_ARM] = best
        return result


def _points_segment(points, a, b):
    """Distances from each row of ``points`` to the segment a-b."""
    ab = b - a
    length2 = float(ab @ ab)
    if length2 <= 1e-18:
        return np.linalg.norm(points - a, axis=1)
    along = np.clip(((points - a) @ ab) / length2, 0.0, 1.0)
    return np.linalg.norm(points - (a + along[:, None] * ab), axis=1)


class PathClearance:
    """Decide, configuration by configuration, whether a path stays clear of the body.

    The first configuration is where the arms already are. An arm that starts
    inside a volume may leave it, never go deeper; once out it stays out. The
    arm outlet applies the same rule (arm_kinematics.hpp).
    """
    TOLERANCE = 1e-3

    def __init__(self, start):
        self.best = dict(start)
        self.escaped = {name: value >= 0.0 for name, value in start.items()}

    def step(self, clearances):
        """Name of the volume this configuration enters, or None when it is acceptable."""
        blocking = None
        for name, value in clearances.items():
            if value >= 0.0:
                self.escaped[name] = True
            elif self.escaped[name] or value < self.best[name] - self.TOLERANCE:
                if blocking is None or value < clearances[blocking]:
                    blocking = name
            else:
                self.best[name] = max(self.best[name], value)
        return blocking
