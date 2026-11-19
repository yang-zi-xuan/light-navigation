"""Normal handback must follow measured lowering, even if command/ACK says done."""
import asyncio
import copy
import unittest
from unittest.mock import patch

from agent_harness.arm_handback import lowered_sample, wait_lowered
from agent_harness.arm_kinematics import ArmModel
from agent_harness.codex_runtime import RobotRuntime


REST = [0, 0, 0, .3, .21, 0, .98, .15, .05, -.03,
        .3, -.21, 0, .98, -.15, .05, .03]


def sample(**changes):
    return dict(engaged=True, state="holding", hold="none", end_effector="inspire_dfq",
                joint_state_age_s=.01, q=list(REST), q_cmd=list(REST), dq=[0.] * 17,
                trajectory={"active": False}, **changes)


class Feedback:
    def __init__(self, states):
        self.states = iter(states)
        self.now = 0.
        self.arm_stop_generation = 0
        self.load_arm_model = ArmModel.load

    def clock(self):
        return self.now

    async def arm_state(self):
        self.now += .1
        self.last = next(self.states, getattr(self, "last", None))
        return copy.deepcopy(self.last)


class LoweringTests(unittest.IsolatedAsyncioTestCase):
    def test_both_end_effectors_have_a_measured_lowered_stance(self):
        for end_effector in ("rubber_hand", "inspire_dfq"):
            self.assertIsNone(lowered_sample(sample(), ArmModel.load(end_effector)))

    def test_commanded_lowering_cannot_hide_a_raised_real_hand(self):
        arm = sample()
        arm["q"][3:10] = [0, 0, 0, .3, 0, 0, 0]
        self.assertEqual(lowered_sample(arm, ArmModel.load("inspire_dfq")), "arms_not_lowered")
        arm = sample()
        arm["q"][10:] = [0, 0, 0, .3, 0, 0, 0]
        self.assertEqual(lowered_sample(arm, ArmModel.load("inspire_dfq")), "arms_not_lowered")

    def test_stale_invalid_and_moving_feedback_never_passes(self):
        model = ArmModel.load("inspire_dfq")
        for age in (-1, 1, float("nan"), True):
            arm = sample(); arm["joint_state_age_s"] = age
            self.assertEqual(lowered_sample(arm, model), "arm_lowering_feedback_stale")
        for key in ("q", "dq"):
            for value in (None, [0] * 16, [float("nan")] * 17):
                arm = sample(); arm[key] = value
                self.assertEqual(lowered_sample(arm, model), "arm_lowering_feedback_invalid")
        arm = sample(); arm["dq"][10] = .2
        self.assertEqual(lowered_sample(arm, model), "arms_not_settled")
        for waist_axis in range(3):
            arm = sample(); arm["dq"][waist_axis] = .2
            self.assertEqual(lowered_sample(arm, model), "arms_not_settled")

    async def test_waits_for_motion_and_continuous_settling(self):
        moving = sample(); moving.update(state="moving", trajectory={"active": True})
        settling = sample(); settling["dq"][10] = .1
        feedback = Feedback([moving, sample(), settling, sample(), sample(), sample(), sample()])
        with patch("agent_harness.arm_handback.asyncio.sleep", return_value=None):
            self.assertIsNone(await wait_lowered(feedback, 0))
        self.assertGreaterEqual(feedback.now, .6)

    async def test_timeout_or_takeover_never_releases(self):
        moving = sample(); moving.update(state="moving", trajectory={"active": True})
        with patch("agent_harness.arm_handback.asyncio.sleep", return_value=None):
            self.assertEqual(await wait_lowered(Feedback([moving]), 0, .2), "arm_lowering_timeout")
            takeover = sample(); takeover.update(engaged=False, state="released", fault="manual_takeover")
            self.assertEqual(await wait_lowered(Feedback([takeover]), 0), "manual_takeover")
            feedback = Feedback([sample()]); feedback.arm_stop_generation = 1
            self.assertEqual(await wait_lowered(feedback, 0), "arm_release_interrupted")

    async def test_runtime_hands_back_only_after_measured_lowering(self):
        calls = []
        arm = sample()
        arm.update(state="moving", trajectory={"active": True})
        reads = 0

        def request(payload, timeout_ms=0):
            nonlocal reads
            calls.append(payload["op"])
            if payload["op"] == "arm_state":
                reads += 1
                if reads >= 4:
                    arm.update(state="holding", trajectory={"active": False})
                return {"ok": True, "arm": copy.deepcopy(arm)}
            if payload["op"] == "arm_release":
                self.assertGreaterEqual(reads, 6)
                self.assertEqual(arm["state"], "holding")
                return {"ok": True, "accepted": True, "released": True,
                        "mode_restore_confirmed": True, "arm": {"state": "released"}}
            raise AssertionError(payload)

        runtime = RobotRuntime(controller="official", request=request)
        try:
            result = await runtime.arm_release({"request_id": "release", "reason": "lower then return"})
            self.assertTrue(result["released"] and result["arms_lowered"])
            self.assertEqual(calls.count("arm_release"), 1)
        finally:
            await runtime.close(cancel=False)

    async def test_runtime_refuses_raised_hand_without_sending_release(self):
        calls = []
        arm = sample(); arm["q"][10:] = [0, 0, 0, .3, 0, 0, 0]

        def request(payload, timeout_ms=0):
            calls.append(payload["op"])
            self.assertEqual(payload["op"], "arm_state")
            return {"ok": True, "arm": copy.deepcopy(arm)}

        runtime = RobotRuntime(controller="official", request=request)
        try:
            result = await runtime.arm_release({"request_id": "release", "reason": "return"})
            self.assertEqual(result["error"], "arms_not_lowered")
            self.assertFalse(result["released"] or result["completed"])
            self.assertNotIn("arm_release", calls)
        finally:
            await runtime.close(cancel=False)

    async def test_missing_state_does_not_skip_lowering_if_outlet_recovers(self):
        def request(payload, timeout_ms=0):
            self.assertEqual(payload["op"], "arm_state", "must not release on missing feedback")
            return {"ok": False, "error": "arm_outlet_unavailable", "dispatched": False}

        runtime = RobotRuntime(controller="official", request=request)
        try:
            result = await runtime.arm_release({"request_id": "missing-state", "reason": "return"})
            self.assertEqual(result["error"], "arm_outlet_unavailable")
            self.assertFalse(result["completed"] or result["released"])
        finally:
            await runtime.close(cancel=False)

    async def test_explicit_stop_during_lowering_prevents_normal_release(self):
        reads = 0
        arm = sample(); arm.update(state="moving", trajectory={"active": True})

        def request(payload, timeout_ms=0):
            nonlocal reads
            self.assertEqual(payload["op"], "arm_state")
            reads += 1
            if reads == 3:
                runtime.arm_stop_generation += 1
            return {"ok": True, "arm": copy.deepcopy(arm)}

        runtime = RobotRuntime(controller="official", request=request)
        try:
            result = await runtime.arm_release({"request_id": "stopped", "reason": "return"})
            self.assertEqual(result["error"], "arm_release_interrupted")
            self.assertFalse(result["completed"] or result["released"])
        finally:
            await runtime.close(cancel=False)

    async def test_legacy_released_state_cannot_claim_official_mode_restoration(self):
        for fault in (None, "manual_takeover"):
            def request(payload, timeout_ms=0):
                if payload["op"] == "arm_state":
                    return {"ok": True, "arm": sample()}
                self.assertEqual(payload["op"], "arm_release")
                return {"ok": True, "accepted": True, "arm": {
                    "state": "released", "engaged": False, "handback_confirmed": False, "fault": fault}}

            runtime = RobotRuntime(controller="official", request=request)
            try:
                result = await runtime.arm_release({"request_id": "legacy", "reason": "return"})
                self.assertTrue(result["released"])
                self.assertFalse(result["ok"] or result["completed"] or result["mode_restore_confirmed"])
                self.assertEqual(result["error"], fault or "arm_official_handback_unconfirmed")
            finally:
                await runtime.close(cancel=False)


if __name__ == "__main__":
    unittest.main()
