"""Measured prerequisites for a normal handback; emergency release stays independent."""
from __future__ import annotations

import asyncio
import math

import numpy as np


LOWER_WAIT_S = 185.0  # The outlet permits trajectories up to 180 seconds.
SETTLE_S = 0.2
SETTLE_SPEED_RAD_S = 0.05


def lowered_sample(arm, model):
    """Check both real palms, never the command-derived model-facing arm summary."""
    age = arm.get("joint_state_age_s")
    freshness = model.data["control"]["lowstate_hold_s"]
    if (isinstance(age, bool) or not isinstance(age, (int, float)) or
            not math.isfinite(age) or not 0 <= age <= freshness):
        return "arm_lowering_feedback_stale"
    vectors = []
    for key in ("q", "dq"):
        value = arm.get(key)
        if (not isinstance(value, list) or len(value) != 17 or
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                    not math.isfinite(v) for v in value)):
            return "arm_lowering_feedback_invalid"
        vectors.append(np.asarray(value, dtype=float))
    q, dq = vectors
    # Both supported hands hang below the pelvis at rest (rubber ~-0.14 m,
    # DFQ ~-0.17 m). This envelope permits normal stance variation but excludes
    # a hand held forward, across the body or above the pelvis.
    for side, sign in (("left", 1), ("right", -1)):
        x, y, z = model.tool_position(q, side)
        if not (-0.15 <= x <= 0.15 and 0.12 <= sign * y <= 0.40 and z <= -0.08):
            return "arms_not_lowered"
    # Waist motion moves the palms too, and the waist is handed back together
    # with the arms. Still arm joints alone do not establish a settled stance.
    if np.max(np.abs(dq)) > SETTLE_SPEED_RAD_S:
        return "arms_not_settled"
    return None


async def wait_lowered(runtime, generation, timeout_s=LOWER_WAIT_S):
    """Let an accepted lowering move finish; never cancel it to hand control back."""
    deadline = runtime.clock() + timeout_s
    stable_since = None
    last_problem = "arm_lowering_timeout"
    while True:
        if generation != runtime.arm_stop_generation:
            return "arm_release_interrupted"
        arm = await runtime.arm_state()
        if generation != runtime.arm_stop_generation:
            return "arm_release_interrupted"
        if "unavailable" in arm:
            return arm["unavailable"]
        if arm.get("fault"):
            return arm["fault"]
        if not arm.get("engaged") or arm.get("state") in ("released", "releasing"):
            return "arm_released_before_lowering_confirmed"
        if arm.get("hold") not in (None, "", "none"):
            return arm["hold"]
        if arm.get("state") in ("engaging", "moving") or (arm.get("trajectory") or {}).get("active"):
            stable_since = None
            last_problem = "arm_lowering_timeout"
        elif arm.get("state") != "holding":
            return "arm_lowering_state_unconfirmed"
        else:
            try:
                model = runtime.load_arm_model(arm.get("end_effector"))
                problem = lowered_sample(arm, model)
            except (KeyError, TypeError, ValueError, ArithmeticError):
                return "arm_lowering_feedback_invalid"
            if problem not in (None, "arms_not_settled"):
                return problem
            now = runtime.clock()
            if problem is None:
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= SETTLE_S:
                    return None
            else:
                stable_since = None
            last_problem = "arms_not_settled"
        if runtime.clock() >= deadline:
            return last_problem
        await asyncio.sleep(0.05)
