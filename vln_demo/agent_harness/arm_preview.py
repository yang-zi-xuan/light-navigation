"""Read-only DFQ fingertip FK and official arm path preview in the pelvis frame."""
from __future__ import annotations

import math
import uuid

import numpy as np

from .arm_kinematics import WAIST, axis_rotation, matrix_rpy, rotation_vector, rpy_matrix
from .arm_plan import (ORIENTATION_TOLERANCE_RAD, POSITION_TOLERANCE_M, ArmPlanError,
                       interpolate, planning_configuration)
from .inspire_dfq_index_plan import index_tip_in_wrist
from .official_arm_ik import request_plan


def _aim(rotation, current_direction, approach):
    """Rotate the measured palm by the shortest arc that aims the fingertip."""
    desired = np.asarray(approach, dtype=float)
    norm = np.linalg.norm(desired)
    if norm < 1e-9:
        raise ArmPlanError("invalid_approach_direction", "approach_body must be nonzero")
    desired /= norm
    axis = np.cross(current_direction, desired)
    sine = np.linalg.norm(axis)
    cosine = np.dot(current_direction, desired)
    if sine > 1e-9:
        return axis_rotation(axis / sine, math.atan2(sine, cosine)) @ rotation
    if cosine >= 0:
        return rotation
    # At 180 degrees the shortest rotation axis is not unique.
    reference = np.eye(3)[np.argmin(abs(current_direction))]
    axis = np.cross(current_direction, reference)
    return axis_rotation(axis / np.linalg.norm(axis), math.pi) @ rotation


def _tip_path(model, side, offset, plan, target, direction):
    """Sample the index pad along the actual planned joint path, including detours."""
    start = np.asarray(plan["q_start"])
    previous = start
    tip_start = model.arm(start, side)
    origin = tip_start["tool"] + tip_start["rotation"] @ offset
    segment = target - origin
    squared_length = np.dot(segment, segment)
    overrun = max(0., float(np.dot(origin - target, direction)))
    deviation = 0.
    tip = origin
    for point in plan["points"]:
        end = np.concatenate((start[:WAIST], point))
        for q in interpolate(previous, end, model.data["limits"]["max_check_step_rad"]):
            hand = model.arm(q, side)
            tip = hand["tool"] + hand["rotation"] @ offset
            fraction = np.clip(np.dot(tip - origin, segment) / squared_length, 0., 1.) if squared_length else 0.
            deviation = max(deviation, np.linalg.norm(tip - (origin + fraction * segment)))
            overrun = max(overrun, np.dot(tip - target, direction))
        previous = end
    return {"planned_end_xyz_m": tip.tolist(), "sampled_max_deviation_m": round(float(deviation), 5),
            "sampled_max_beyond_target_m": round(float(overrun), 5)}


def preview_index(arm, model, args):
    side = args["side"]
    result = {"ok": True, "preview_only": True, "dispatched": False, "frame": "body", "side": side,
              "end_effector": model.end_effector, "index_angle": args["index_angle"],
              "geometry": "DFQ_URDF_with_simulated_index_coupling", "physically_calibrated": False,
              "environment_checked": False, "contact_confirmed": None}
    try:
        # FK always uses actual joint feedback. A planned trajectory from a
        # held position instead starts at the existing continuous arm command.
        measured, _ = planning_configuration(arm, model, use_command=False)
        hand = model.arm(measured, side)
        wrist_tip, tip_frame = index_tip_in_wrist(side, args["index_angle"])
        offset = wrist_tip - model.tool
        rotation = hand["rotation"]
        current = hand["tool"] + rotation @ offset
        pad_frame = rotation @ tip_frame
        result.update(joint_sample_age_s=arm["joint_state_age_s"], current_fingertip={
            "xyz_m": current.tolist(), "direction_body": pad_frame[:, 0].tolist(),
            "rpy_deg": np.degrees(matrix_rpy(pad_frame)).tolist()})
        if "target" not in args:
            return result
        if arm.get("state") not in ("released", "holding") or (arm.get("trajectory") or {}).get("active"):
            raise ArmPlanError("arm_busy", "preview the target from a stationary arm")
        if arm.get("arm_motion_policy") != "joint_trajectory":
            raise ArmPlanError("arm_outlet_update_required")
        _, seed = planning_configuration(arm, model, use_command=bool(arm.get("engaged")))
        result["seed_source"] = "measured_waist_commanded_arms" if arm.get("engaged") else "measured_joints"
        target = np.asarray(args["target"])
        if "approach_body" in args:
            rotation = _aim(rotation, pad_frame[:, 0], args["approach_body"])
        elif "roll_deg" in args:
            rotation = rpy_matrix(np.radians([args[key] for key in ("roll_deg", "pitch_deg", "yaw_deg")]))
        palm = target - rotation @ offset
        rpy = matrix_rpy(rotation)
        palm_args = dict(zip("xyz", palm.tolist()))
        palm_args.update(zip(("roll_deg", "pitch_deg", "yaw_deg"), np.degrees(rpy).tolist()))
        result["target_palm"] = palm_args
        try:
            plan = request_plan(model.end_effector, seed, side, palm.tolist(), speed_m_s=args.get("speed_m_s"),
                                orientation_rpy_rad=rpy.tolist())
        except ArmPlanError as exc:
            # A held arm can have a matching command while the measured
            # fingertip is still tracking. Confirm the measured pose separately.
            if (exc.code == "empty_arm_move" and np.linalg.norm(target - current) <= POSITION_TOLERANCE_M and
                    np.linalg.norm(rotation_vector(rotation @ hand["rotation"].T)) <= ORIENTATION_TOLERANCE_RAD):
                result.update(reachable=True, status="already_at_target", move_required=False)
                return result
            raise
        result.update(reachable=True, move_required=True, path={key: plan[key] for key in
                      ("duration_s", "path_m", "detour", "detour_kind")})
        result["path"].update(_tip_path(model, side, offset, plan, target, rotation @ tip_frame[:, 0]))
        move = {**palm_args, "request_id": "tip-" + uuid.uuid4().hex, "reason": "移动到已预检的食指目标",
                "side": side, "relative": False}
        if "speed_m_s" in args:
            move["speed_m_s"] = args["speed_m_s"]
        result["move_arguments"] = move
    except ArmPlanError as exc:
        # Search failure describes this checked plan. A missing solver or stale
        # feedback says nothing about the physical workspace.
        result.update(ok=False, error=exc.code, detail=str(exc), facts=exc.facts,
                      reachable=False if exc.code in ("target_unreachable", "path_through_body") else None)
    return result
