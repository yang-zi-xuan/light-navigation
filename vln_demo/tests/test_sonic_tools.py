from __future__ import annotations

import asyncio
import copy
import json
import math
import os
import unittest
from unittest.mock import MagicMock, patch

from agent_harness.codex_runtime import RobotRuntime, _PalmSampleWindow
from agent_harness.codex_tools import catalogue, validate
from agent_harness.model_projection import compact_codex_result
from agent_harness.sonic_outlet import request


class PalmSampleWindowTests(unittest.TestCase):
    def test_full_window_gap_bound_and_stale_endpoint(self):
        window = _PalmSampleWindow()
        for t in (0, .5, 1., 1.5):
            window.observe(t, (.2, 0, 0), .02)
        self.assertEqual(window.report(1.5)["observation"], "insufficient_continuous_feedback")
        window.observe(2., (.2, 0, 0), .02)
        self.assertEqual(window.report(2.)["observation"], "sampled_stall")
        self.assertEqual(window.report(2.501)["observation"], "insufficient_continuous_feedback")
        window.observe(2.501, (.2, 0, 0), .02)
        self.assertEqual(window.report(2.501)["window_distinct_samples"], 1)

    def test_xyz_diagonal_and_all_errors_include_excursions(self):
        for middle, error in (((0., 0., 0.), .005), ((.0007, .0007, .0007), .025)):
            window = _PalmSampleWindow()
            for k in range(9):
                window.observe(k*.25, middle if k == 4 else (0., 0., 0.), error if k == 4 else .03)
            self.assertEqual(window.report(2.)["observation"], "no_sampled_stall")
            for k in range(9, 18):
                window.observe(k*.25, (0., 0., 0.), .03)
            self.assertEqual(window.report(4.25)["observation"], "sampled_stall")


class FakeSonic:
    def __init__(self):
        self.calls = []
        self.requests = {}
        self.hands = {side: {"status": "released", "feedback_source": "joint_fk",
                             "measured_pose": {"position_m": [.3, .2, .1],
                                               "orientation_wxyz": [1, 0, 0, 0]}}
                      for side in ("left", "right")}
        self.motion_epoch = 4
        self.boot_id = "sonic-boot-1"
        self.shadow = False
        self.capabilities = {}
        self.ready = True
        self.drop_reply = False

    def request(self, data, timeout):
        self.calls.append(data)
        operation = data["op"]
        if operation == "status":
            return {"ok": True, "mode": "sonic_planner", "ready": self.ready,
                    "shadow": self.shadow, "motion_epoch": self.motion_epoch, "boot_id": self.boot_id,
                    "requests": copy.deepcopy(self.requests), "hands": copy.deepcopy(self.hands), **self.capabilities}
        if operation == "arm_move":
            if self.drop_reply:
                return {"ok": False, "error": "sonic_reply_unavailable", "transport_unknown": True}
            rid, side = data["request_id"], data["side"]
            self.requests[rid] = {"status": "tracking"}
            self.hands[side].update(request_id=rid, status="tracking")
        elif operation == "arm_release":
            for hand in self.hands.values():
                hand["status"] = "releasing"
        elif operation == "arm_cancel":
            for hand in self.hands.values():
                if hand.get("request_id") == data["request_id"]:
                    hand["status"] = "aborted"
        elif operation == "stop":
            self.motion_epoch += 1
        else:
            raise AssertionError(data)
        return {"ok": True, "accepted": True}


class SonicTransportTests(unittest.TestCase):
    def test_one_newline_delimited_request_and_fragmented_reply(self):
        connection = MagicMock()
        connection.__enter__.return_value = connection
        connection.recv.side_effect = [b'{"ok":true,', b'"ready":true}\n']
        operation = {"op": "status"}
        with patch.dict(os.environ, {"SONIC_CONTROL_SOCKET": "/tmp/sonic-test.sock"}), \
                patch("agent_harness.sonic_outlet.socket.AF_UNIX", 1, create=True), \
                patch("agent_harness.sonic_outlet.socket.socket", return_value=connection):
            reply = request(operation)
        self.assertEqual(reply, {"ok": True, "ready": True})
        connection.connect.assert_called_once_with("/tmp/sonic-test.sock")
        packet = connection.sendall.call_args.args[0]
        self.assertTrue(packet.endswith(b"\n"))
        self.assertEqual(json.loads(packet), operation)


class SonicToolsTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.sonic = FakeSonic()
        self.bridge_requests = []
        self.control_available = True
        self.bridge_boot_id = self.sonic.boot_id
        self.control_overrides = {}
        self.manual = False
        self.runtime = RobotRuntime(controller="sonic", request=self.bridge,
                                    sonic_request=self.sonic.request)

    def bridge(self, data, timeout):
        self.bridge_requests.append(data)
        if data.get("op") == "lidar_state":
            return {"ok": True, "control": {"controller": "sonic", "available": self.control_available,
                                             "boot_id": self.bridge_boot_id, "motion_epoch": self.sonic.motion_epoch,
                                             "shadow": self.sonic.shadow, **self.control_overrides},
                    "operator_paused": self.manual}
        if data.get("op") == "cancel_lidar_goal":
            return {"ok": True, "cancelled": True}
        raise AssertionError(data)

    def args(self, rid="hand1", side="left"):
        return {"request_id": rid, "reason": "test", "side": side, "reference_point": "sonic_palm",
                "x": .2, "y": .1, "z": -.1}

    async def tool(self, name, args):
        data, _ = await self.runtime.call(name, args)
        return data

    def test_catalogue_requires_explicit_reference_and_preserves_other_profiles(self):
        _, sonic = catalogue("none", "sonic")
        _, official = catalogue("none", "official")
        _, custom = catalogue("none", "custom")
        self.assertIn("robot_arm_release", sonic)
        self.assertNotIn("robot_arm_step", sonic)
        self.assertIn("robot_arm_step", official)
        self.assertNotIn("robot_arm_move", custom)
        for name in ("robot_arm_move", "robot_arm_release"):
            self.assertIn("preview", sonic[name]["inputSchema"]["properties"])
            self.assertNotIn("preview", official[name]["inputSchema"]["properties"])
        old_payload = self.args()
        old_payload.pop("reference_point")
        validate("robot_arm_move", old_payload, official)
        with self.assertRaises(Exception):
            validate("robot_arm_move", old_payload, sonic)
        self.assertIn("里程计", sonic["robot_move"]["description"])

    async def test_arm_targets_independent_and_acceptance_not_completion(self):
        left = self.args()
        left.update(relative=True, roll_deg=0, pitch_deg=0, yaw_deg=90)
        result = await self.tool("robot_arm_move", left)
        self.assertEqual(result["status"], "accepted", result)
        self.assertFalse(result["completed"])
        request = self.sonic.calls[-1]
        self.assertEqual(request["op"], "arm_move")
        self.assertEqual(request["motion_epoch"], 4)
        self.assertEqual(request["boot_id"], "sonic-boot-1")
        self.assertNotIn("speed_m_s", request)  # use the SONIC configured target speed
        self.assertAlmostEqual(request["position_m"][0], .5)
        self.assertAlmostEqual(request["orientation_wxyz"][3], math.sqrt(.5))
        right = {**self.args("hand2", "right"), "speed_m_s": .6}
        self.assertEqual((await self.tool("robot_arm_move", right))["status"], "accepted")
        self.assertEqual(self.sonic.calls[-1]["speed_m_s"], .6)
        self.assertEqual(self.sonic.hands["left"]["request_id"], result["command_id"])
        self.assertEqual((await self.tool("robot_query", {"request_id": "hand1"}))["status"], "tracking")
        self.sonic.requests[result["command_id"]].update(status="reached", reason="measured_joint_fk")
        self.sonic.hands["left"]["feedback_sample_tick"] = 2
        reached = await self.tool("robot_query", {"request_id": "hand1"})
        self.assertTrue(reached["completed"])
        self.assertEqual(reached["feedback"]["feedback_source"], "joint_fk")
        self.assertNotIn("arm_submit", [call.get("op") for call in self.bridge_requests])

    async def test_bounded_wait_reports_real_fk_progress_and_does_not_change_identity(self):
        args = self.args()
        first = await self.tool("robot_arm_move", args)
        rid = first["command_id"]
        hand = self.sonic.hands["left"]
        hand.update(feedback_sample_tick=10)
        hand["measured_pose"].update(frame_id="pelvis", reference_point="sonic_palm",
                                     position_m=[.1, .1, -.1])
        wait = asyncio.create_task(self.tool("robot_arm_move", {**args, "wait_timeout_s": 2}))
        for _ in range(100):
            if self.runtime.records["hand1"]["receipt"].get("position_residual_m"):
                break
            await asyncio.sleep(.01)
        self.assertIn("position_residual_m", self.runtime.records["hand1"]["receipt"])
        hand["feedback_sample_tick"] = 11
        hand["measured_pose"]["position_m"] = [.2, .1, -.1]
        self.sonic.requests[rid].update(status="reached", reason="measured_joint_fk")
        result = compact_codex_result("robot_arm_move", await asyncio.wait_for(wait, 2.5))
        self.assertEqual(result["wait_outcome"], "reached", result)
        self.assertTrue(result["completed"])
        self.assertTrue(result["replayed"])
        self.assertEqual(result["wait_progress"]["distinct_joint_samples"], 2)
        self.assertAlmostEqual(result["wait_progress"]["position_error_reduction_m"], .1)
        self.assertEqual(sum(c["op"] == "arm_move" for c in self.sonic.calls), 1)
        self.assertNotIn("wait_timeout_s", next(c for c in self.sonic.calls if c["op"] == "arm_move"))

    async def test_bounded_wait_timeout_and_shadow_never_certify_motion(self):
        hand = self.sonic.hands["left"]
        hand.update(feedback_sample_tick=3)
        hand["measured_pose"].update(frame_id="pelvis", reference_point="sonic_palm")
        args = self.args()
        result = await self.tool("robot_arm_move", {**args, "wait_timeout_s": .24})
        self.assertFalse(result["ok"])
        self.assertFalse(result["completed"])
        self.assertEqual(result["wait_outcome"], "timeout")
        self.assertEqual(result["wait_progress"]["distinct_joint_samples"], 1)
        self.assertEqual(result["wait_progress"]["observation"], "insufficient_continuous_feedback")
        self.assertEqual(result["status"], "tracking")
        self.assertEqual(sum(c["op"] == "arm_move" for c in self.sonic.calls), 1)
        self.assertFalse(any(c["op"] in ("arm_cancel", "arm_release", "stop") for c in self.sonic.calls))
        self.sonic.shadow = True
        preview = await self.tool("robot_arm_move", {**self.args("shadow"), "preview": True, "wait_timeout_s": 2})
        self.assertEqual(preview["wait_outcome"], "preview_only")
        self.assertFalse(preview["completed"])

    async def test_long_queries_and_wait_report_different_observation_coverage(self):
        hand = self.sonic.hands["left"]
        hand["measured_pose"].update(frame_id="pelvis", reference_point="sonic_palm")
        hand["feedback_sample_tick"] = 123
        args = self.args()
        first = await self.tool("robot_arm_move", args)
        self.assertNotIn("wait_progress", first)
        self.runtime.clock = lambda: 100.
        await self.tool("robot_query", {"request_id": args["request_id"]})
        self.runtime.clock = lambda: 111.
        hand["feedback_sample_tick"] += 1
        pair = await self.tool("robot_query", {"request_id": args["request_id"]})
        self.assertEqual(pair["tracking_comparison"]["scope"], "two_observations_only")
        self.assertEqual(pair["tracking_comparison"]["query_interval_s"], 11.)
        self.assertNotIn("wait_progress", pair)

        rpc = self.runtime.sonic_rpc
        async def advancing_status(payload, timeout_ms=800):
            if payload["op"] == "status":
                hand["feedback_sample_tick"] += 1
            return await rpc(payload, timeout_ms)
        with patch.object(self.runtime, "sonic_rpc", advancing_status):
            result = await self.tool("robot_arm_move", {**args, "wait_timeout_s": 2.5})
        progress = result["wait_progress"]
        self.assertEqual(result["status"], "tracking", result)
        self.assertFalse(result["completed"])
        self.assertEqual(result["wait_outcome"], "timeout")
        self.assertEqual(progress["observation"], "sampled_stall")
        self.assertGreaterEqual(progress["window_span_s"], 2.)
        self.assertLessEqual(progress["window_max_gap_s"], .5)
        self.assertGreater(progress["window_min_position_error_m"], .005)
        self.assertEqual(progress["position_box_diagonal_m"], 0.)
        self.assertEqual(sum(c["op"] == "arm_move" for c in self.sonic.calls), 1)

    async def test_bounded_wait_preserves_release_and_emergency_stop(self):
        wait = asyncio.create_task(self.tool("robot_arm_move", {**self.args(), "wait_timeout_s": 3}))
        for _ in range(100):
            if self.sonic.requests:
                break
            await asyncio.sleep(.01)
        self.assertTrue(self.sonic.requests)
        release = await asyncio.wait_for(self.tool("robot_arm_release", {"request_id": "release", "reason": "test"}), .8)
        self.assertTrue(release["accepted"])
        stop = await asyncio.wait_for(self.tool("robot_stop", {"reason": "interrupt"}), .8)
        self.assertTrue(stop["ok"])
        result = await asyncio.wait_for(wait, .8)
        self.assertEqual(result["wait_outcome"], "cancelled")
        self.assertFalse(result["completed"])

    async def test_bounded_wait_validates_limits_before_motion(self):
        for invalid in (True, -1, 31, float("nan")):
            result = await self.tool("robot_arm_move", {**self.args(), "wait_timeout_s": invalid})
            self.assertFalse(result["ok"])
        self.assertFalse(self.sonic.calls)
        _, official = catalogue("none", "official")
        self.assertNotIn("wait_timeout_s", official["robot_arm_move"]["inputSchema"]["properties"])

    async def test_stop_acknowledged_before_arm_dispatch_reply_remains_terminal(self):
        dispatched, deliver_ack = asyncio.Event(), asyncio.Event()
        real_rpc = self.runtime.sonic_rpc

        async def delayed_ack(payload, timeout_ms=800):
            reply = await real_rpc(payload, timeout_ms)
            if payload["op"] == "arm_move":
                dispatched.set()
                await deliver_ack.wait()
            return reply

        with patch.object(self.runtime, "sonic_rpc", delayed_ack):
            wait = asyncio.create_task(self.tool("robot_arm_move", {**self.args(), "wait_timeout_s": 2}))
            await asyncio.wait_for(dispatched.wait(), .8)
            stop = await self.tool("robot_stop", {"reason": "during acknowledgement"})
            deliver_ack.set()
            result = await asyncio.wait_for(wait, .8)
        self.assertTrue(stop["ok"])
        self.assertEqual((result["wait_outcome"], result["status"]), ("cancelled", "cancelled"))
        self.assertFalse(result["completed"])

    async def test_shadow_and_manual_preemption_fail_closed(self):
        self.manual = True
        denied = await self.tool("robot_arm_move", self.args())
        self.assertEqual(denied["error"], "sonic_not_ready")
        self.assertNotIn("arm_move", [call["op"] for call in self.sonic.calls])
        self.manual = False
        self.sonic.shadow = True
        denied = await self.tool("robot_arm_move", self.args())
        self.assertEqual(denied["error"], "sonic_shadow_requires_preview")
        self.sonic.hands["left"]["feedback_source"] = "synthetic"
        receipt = await self.tool("robot_arm_move", {**self.args(), "preview": True, "relative": True})
        self.assertTrue(receipt["preview"])
        self.assertFalse(receipt["motor_output"])
        self.assertTrue(self.sonic.calls[-1]["preview"])
        self.assertEqual(receipt["feedback_source"], "synthetic")
        self.assertAlmostEqual(self.sonic.calls[-1]["position_m"][0], .5)
        self.sonic.requests[receipt["command_id"]].update(status="reached", reason="measured_joint_fk")
        status = await self.tool("robot_query", {"request_id": "hand1"})
        self.assertFalse(status["completed"])
        self.assertEqual(status["status"], "tracking")
        self.assertEqual(status["reason"], "synthetic_feedback")
        self.assertFalse(status["motor_output"])
        stale = await self.tool("robot_status", {})
        self.assertTrue(stale["arm"]["shadow"])
        self.assertEqual(stale["arm"]["reference_point"], "sonic_palm")

    async def test_recorded_right_palm_queries_report_two_observations_only(self):
        now = 100.0
        self.runtime.clock = lambda: now
        args = {**self.args("preapproach", "right"), "x": .25, "y": -.18, "z": .1, "speed_m_s": .05}
        await self.tool("robot_arm_move", args)
        lookup = {"request_id": args["request_id"]}
        hand = self.sonic.hands["right"]
        first = [.3788992961542677, -.15174032498369172, .21508876973825644]
        second = [.378929241372495, -.1515814250063398, .21608557755895424]
        for t, pos, residual in ((118.867, first, .17509729495614254),
                                 (137.018, second, .1758016666665972)):
            now = t
            hand["measured_pose"] = {"frame_id": "pelvis", "reference_point": "sonic_palm", "position_m": pos}
            hand["position_error_m"] = residual
            result = compact_codex_result("robot_query", await self.tool("robot_query", lookup))
            self.assertEqual(result["status"], "tracking")
            self.assertFalse(result["completed"])
            if pos is first:
                self.assertNotIn("tracking_comparison", result)
        self.assertEqual(result["since_submission_s"], 37.018)
        for component, expected in zip(result["position_residual_m"], [-.12892924137, -.028418575, -.116085578]):
            self.assertAlmostEqual(component, expected)
        comparison = result["tracking_comparison"]
        self.assertEqual(result["feedback_sample_relation"], "tick_unavailable")
        self.assertEqual(comparison["basis"], "query_receipts_only")
        self.assertAlmostEqual(comparison["palm_displacement_m"], math.dist(first, second))
        self.assertAlmostEqual(comparison["position_error_reduction_m"], -.00070437171045466)
        self.assertEqual(comparison["query_interval_s"], 18.151)
        hand["request_id"] = "a-different-goal-on-the-same-hand"
        different_goal = await self.tool("robot_query", lookup)
        self.assertNotIn("feedback", different_goal)
        self.assertNotIn("tracking_comparison", different_goal)
        self.assertNotIn("position_residual_m", different_goal)

    async def test_reach_requires_a_hardware_sample_without_transport_failure(self):
        accepted = await self.tool("robot_arm_move", self.args())
        lookup = {"request_id": "hand1"}
        hand = self.sonic.hands["left"]
        self.sonic.requests[accepted["command_id"]].update(status="reached", reason="measured_joint_fk")
        for tick in (None, True, -1, 2**32):
            hand["feedback_sample_tick"] = tick
            result = await self.tool("robot_query", lookup)
            self.assertFalse(result["completed"])
            self.assertTrue(result["current_status_unknown"])
        hand["feedback_sample_tick"] = 36
        self.assertFalse((await self.tool("robot_query", lookup))["completed"])
        hand["feedback_sample_tick"] = 37
        self.assertTrue((await self.tool("robot_query", lookup))["completed"])

    async def test_regressed_tick_never_establishes_motion_or_reach(self):
        accepted = await self.tool("robot_arm_move", self.args())
        lookup = {"request_id": "hand1"}
        hand = self.sonic.hands["left"]
        hand["measured_pose"].update(frame_id="pelvis", reference_point="sonic_palm")
        hand["feedback_sample_tick"] = 104
        await self.tool("robot_query", lookup)
        hand["feedback_sample_tick"] = 101
        regressed = await self.tool("robot_query", lookup)
        self.assertTrue(regressed.get("current_status_unknown"))
        self.assertNotIn("tracking_comparison", regressed)
        self.sonic.requests[accepted["command_id"]].update(status="reached", reason="measured_joint_fk")
        for tick in (102, 104, 104 + 2**31):
            hand["feedback_sample_tick"] = tick
            self.assertFalse((await self.tool("robot_query", lookup))["completed"])
        hand["feedback_sample_tick"] = 105
        self.assertTrue((await self.tool("robot_query", lookup))["completed"])
        self.assertEqual(sum(row["op"] == "arm_move" for row in self.sonic.calls), 1)

    async def test_cached_tracking_frame_cannot_newly_confirm_reached(self):
        accepted = await self.tool("robot_arm_move", self.args())
        lookup = {"request_id": "hand1"}
        hand = self.sonic.hands["left"]
        hand["feedback_sample_tick"] = 913
        self.assertEqual((await self.tool("robot_query", lookup))["status"], "tracking")
        self.sonic.requests[accepted["command_id"]].update(status="reached", reason="measured_joint_fk")
        self.assertFalse((await self.tool("robot_query", lookup))["completed"])
        hand["feedback_sample_tick"] = 914
        self.assertTrue((await self.tool("robot_query", lookup))["completed"])
        self.assertTrue((await self.tool("robot_query", lookup))["completed"])

    async def test_reference_limit_only_from_current_matching_request(self):
        accepted = await self.tool("robot_arm_move", self.args())
        wire = accepted["command_id"]
        lookup = {"request_id": "hand1"}
        record = self.sonic.requests[wire]
        hand = self.sonic.hands["left"]
        for value in (True, False):
            record["position_reference_limited"] = value
            result = compact_codex_result("robot_query", await self.tool("robot_query", lookup))
            self.assertIs(result["position_reference_limited"], value)
        with patch.object(self.runtime, "sonic_request", return_value={"ok": False, "error": "timeout"}):
            self.assertNotIn("position_reference_limited", await self.tool("robot_query", lookup))
        for invalid in (1, None):
            record["position_reference_limited"] = invalid
            self.assertNotIn("position_reference_limited", await self.tool("robot_query", lookup))
        del record["position_reference_limited"]
        self.assertNotIn("position_reference_limited", await self.tool("robot_query", lookup))
        record["position_reference_limited"] = True
        hand["request_id"] = "replacement"
        self.assertNotIn("position_reference_limited", await self.tool("robot_query", lookup))
        hand["request_id"] = wire
        self.sonic.ready = False
        self.assertNotIn("position_reference_limited", await self.tool("robot_query", lookup))
        self.sonic.ready = True
        self.sonic.motion_epoch += 1
        self.assertNotIn("position_reference_limited", await self.tool("robot_query", lookup))

    async def test_repeated_hardware_tick_wrap_and_missing_poll(self):
        now = 101.0
        self.runtime.clock = lambda: now
        await self.tool("robot_arm_move", self.args())
        lookup = {"request_id": "hand1"}
        hand = self.sonic.hands["left"]
        hand["measured_pose"].update(frame_id="pelvis", reference_point="sonic_palm")
        hand["feedback_sample_tick"] = 2**32 - 1
        first = await self.tool("robot_query", lookup)
        self.assertEqual(first["feedback_sample_relation"], "first_observation")
        now += .1
        duplicate = await self.tool("robot_query", lookup)
        self.assertEqual(duplicate["feedback_sample_relation"], "same_tick")
        self.assertNotIn("tracking_comparison", duplicate)
        now += .2
        hand["feedback_sample_tick"] = 0
        wrapped = await self.tool("robot_query", lookup)
        self.assertEqual(wrapped["feedback_sample_relation"], "distinct_ticks")
        self.assertEqual(wrapped["tracking_comparison"]["query_interval_s"], .3)
        self.assertEqual(wrapped["tracking_comparison"]["basis"], "distinct_lowstate_ticks")
        with patch.object(self.runtime, "sonic_request", return_value={"ok": False, "error": "timeout"}):
            lost = await self.tool("robot_query", lookup)
        self.assertNotIn("position_residual_m", lost)
        self.assertNotIn("tracking_comparison", lost)
        now += .3
        hand["feedback_sample_tick"] = 20
        recovered = await self.tool("robot_query", lookup)
        self.assertEqual(recovered["feedback_sample_relation"], "first_observation")
        self.assertNotIn("tracking_comparison", recovered)

    async def test_query_failure_after_reach_does_not_return_cached_fk_as_current(self):
        accepted = await self.tool("robot_arm_move", self.args())
        wire = accepted["command_id"]
        self.sonic.requests[wire].update(status="reached", reason="measured_joint_fk")
        hand = self.sonic.hands["left"]
        hand["feedback_sample_tick"] = 2**32-2
        lookup = {"request_id": "hand1"}
        reached = await self.tool("robot_query", lookup)
        self.assertTrue(reached["completed"])
        with patch.object(self.runtime, "sonic_request", return_value={"ok": False, "error": "timeout"}):
            lost = await self.tool("robot_query", lookup)
        self.assertFalse(lost["ok"])
        self.assertFalse(lost["completed"])
        self.assertEqual(lost["last_known_status"], "reached")
        self.assertTrue(lost["current_status_unknown"])
        self.assertNotIn("feedback", lost)
        # Restore the persisted request as a new tool client would after a gap.
        self.runtime = RobotRuntime(controller="sonic", request=self.bridge, sonic_request=self.sonic.request,
                                    saved=json.loads(json.dumps(self.runtime.export())))
        for tick in (2**32-2, 2**32-3, None):
            hand["feedback_sample_tick"] = tick
            same = await self.tool("robot_query", lookup)
            self.assertFalse(same["completed"])
            self.assertTrue(same["current_status_unknown"])
            self.assertNotIn("feedback", same)
        hand["feedback_sample_tick"] = 0
        self.sonic.ready = False
        self.assertFalse((await self.tool("robot_query", lookup))["completed"])
        self.sonic.ready = True
        recovered = await self.tool("robot_query", lookup)
        self.assertTrue(recovered["completed"])
        self.assertEqual(recovered["command_id"], wire)
        self.assertEqual(sum(row["op"] == "arm_move" for row in self.sonic.calls), 1)
        self.sonic.boot_id = "restarted-with-old-hand-state"
        restarted = await self.tool("robot_query", lookup)
        self.assertEqual(restarted["status"], "aborted")
        self.assertNotIn("feedback", restarted)

    async def test_recovery_without_a_prior_tick_requires_two_distinct_samples(self):
        args = self.args()
        accepted = await self.tool("robot_arm_move", args)
        wire = accepted["command_id"]
        lookup = {"request_id": args["request_id"]}
        with patch.object(self.runtime, "sonic_request", return_value={"ok":False, "error":"timeout"}):
            self.assertTrue((await self.tool("robot_query", lookup))["current_status_unknown"])
        self.sonic.hands["left"].update(feedback_sample_tick=10)
        self.sonic.requests[wire].update(status="reached", reason="measured_joint_fk")
        for _ in range(2):
            self.assertFalse((await self.tool("robot_query", lookup))["completed"])
        self.sonic.hands["left"]["feedback_sample_tick"] = 11
        self.assertTrue((await self.tool("robot_query", lookup))["completed"])

    async def test_ready_loss_preserves_request_until_new_tick_or_epoch_change(self):
        args = self.args()
        wire = (await self.tool("robot_arm_move", args))["command_id"]
        lookup = {"request_id": args["request_id"]}
        self.sonic.hands["left"]["feedback_sample_tick"] = 7
        self.sonic.requests[wire].update(status="reached", reason="measured_joint_fk")
        self.assertTrue((await self.tool("robot_query", lookup))["completed"])
        self.sonic.ready = False
        paused = await self.tool("robot_query", lookup)
        self.assertTrue(paused["current_status_unknown"])
        self.assertFalse(paused["completed"])
        self.sonic.ready = True
        same = await self.tool("robot_query", lookup)
        self.assertFalse(same["completed"])
        self.assertEqual(same["query_error"], "awaiting_new_joint_feedback")
        self.sonic.motion_epoch += 1
        self.sonic.hands["left"]["feedback_sample_tick"] = 8
        changed = await self.tool("robot_query", lookup)
        self.assertEqual(changed["status"], "aborted")
        self.assertEqual(changed["reason"], "motion_epoch_changed")

    async def test_acknowledgement_lost_then_resolved_only_by_matching_remote_record(self):
        self.sonic.drop_reply = True
        args = self.args()
        unknown = await self.tool("robot_arm_move", args)
        self.sonic.requests[unknown["command_id"]] = {"status": "tracking"}
        recovered = await self.tool("robot_query", {"request_id": args["request_id"]})
        self.assertTrue(recovered["ok"] and recovered["accepted"] and recovered["dispatched"])
        self.assertFalse(recovered["command_outcome_unknown"])
        self.assertNotIn("transport_unknown", recovered)
        self.assertNotIn("error", recovered)
        self.assertEqual(sum(call["op"] == "arm_move" for call in self.sonic.calls), 1)

    async def test_preview_fences_move_and_release_on_the_same_ready_shadow_instance(self):
        for name, data in (("robot_arm_move", self.args()),
                           ("robot_arm_release", {"request_id": "release", "reason": "test"})):
            args = {**data, "preview": True}
            self.sonic.shadow = False
            self.assertEqual((await self.tool(name, args))["error"], "sonic_preview_requires_shadow")
            self.sonic.shadow = True
            self.assertEqual((await self.tool(name, data))["error"], "sonic_shadow_requires_preview")
            self.manual = True
            self.assertEqual((await self.tool(name, args))["error"], "sonic_not_ready")
            self.manual = False
            for field, value in (("boot_id", "previous-instance"), ("motion_epoch", 0), ("shadow", False)):
                self.control_overrides = {field: value}
                self.assertEqual((await self.tool(name, args))["error"], "sonic_shadow_bridge_mismatch")
            self.control_overrides.clear()
        self.assertTrue(all(call["op"] == "status" for call in self.sonic.calls))
        args = {**self.args(), "preview": True}
        accepted = await self.tool("robot_arm_move", args)
        self.sonic.motion_epoch += 1
        queried = await self.tool("robot_query", {"request_id": args["request_id"]})
        self.assertTrue(accepted["accepted"])
        self.assertEqual(queried["status"], "aborted")
        self.assertFalse(queried["completed"])
        release = await self.tool("robot_arm_release", {"request_id": "release", "reason": "test", "preview": True})
        self.assertTrue(release["accepted"])
        self.assertFalse(release["motor_output"])
        for hand in self.sonic.hands.values():
            hand["status"] = "released"
        released = await self.tool("robot_query", {"request_id": "release"})
        self.assertEqual(released["status"], "released")
        self.assertFalse(released["completed"])
        self.assertFalse(released["motor_output"])

    async def test_release_keeps_navigation_while_stop_cancels_both(self):
        await self.tool("robot_arm_move", self.args())
        self.runtime.dispatched = True
        release = await self.tool("robot_arm_release", {"request_id": "release", "reason": "test"})
        self.assertEqual(release["status"], "accepted")
        self.assertNotIn("cancel_lidar_goal", [call.get("op") for call in self.bridge_requests])
        for hand in self.sonic.hands.values():
            hand["status"] = "released"
        self.assertEqual((await self.tool("robot_query", {"request_id": "release"}))["status"], "released")
        stop = await self.tool("robot_stop", {"reason": "test"})
        self.assertEqual(stop["status"], "stop_requested")
        self.assertEqual(self.sonic.calls[-1]["op"], "stop")
        self.assertIn("cancel_lidar_goal", [call.get("op") for call in self.bridge_requests])
        arm = await self.tool("robot_query", {"request_id": "hand1"})
        self.assertFalse(arm["completed"])

    async def test_stationary_profile_accepts_arm_but_no_walking_or_route_goals(self):
        self.control_available = False
        self.control_overrides = {"walking_available": False, "arm_available": True}
        self.sonic.capabilities = {"walking_available": False, "standing_envelope": {"speed_m_s": .08}}
        arm = await self.tool("robot_arm_move", self.args())
        self.assertTrue(arm["accepted"])
        self.assertEqual(arm["scope"], "stationary_sonic_palm")
        self.assertEqual(self.sonic.calls[-1]["speed_m_s"], .08)
        for tool, args in (("robot_goal", {"x": 1, "y": 0}),
                           ("robot_move", {"segments": [{"forward_m": .1}], "observation_token": "seen"})):
            result = await self.tool(tool, {"request_id": "walk", "reason": "test", **args})
            self.assertEqual(result["error"], "sonic_stationary_only")
            self.assertFalse(result["dispatched"])
        self.assertTrue(all(op["op"] == "lidar_state" for op in self.bridge_requests))

    async def test_close_cancels_only_the_closing_sessions_hand(self):
        result = await self.tool("robot_arm_move", self.args())
        self.sonic.hands["right"].update(request_id="outside-session", status="tracking")
        await self.runtime.close()
        cancel = self.sonic.calls[-1]
        self.assertEqual(cancel["op"], "arm_cancel")
        self.assertEqual(cancel["request_id"], result["command_id"])
        self.assertEqual(self.sonic.hands["right"]["status"], "tracking")
        self.assertNotIn("stop", [call["op"] for call in self.sonic.calls])

    async def test_daemon_restart_invalidates_old_receipts_even_if_epoch_repeats(self):
        args = self.args()
        await self.tool("robot_arm_move", args)
        self.sonic.boot_id = "sonic-boot-2"
        self.sonic.requests.clear()
        result = await self.tool("robot_query", {"request_id": args["request_id"]})
        self.assertEqual(result["status"], "aborted")
        self.assertEqual(result["reason"], "sonic_restarted")
        self.assertFalse(result["completed"])
        new = await self.tool("robot_arm_move", self.args("new"))
        self.assertEqual(new["error"], "sonic_not_ready")

    async def test_timeout_does_not_resend_and_blocks_a_new_target(self):
        self.sonic.drop_reply = True
        args = self.args()
        result = await self.tool("robot_arm_move", args)
        self.assertTrue(result["command_outcome_unknown"])
        self.assertTrue((await self.tool("robot_arm_move", args))["replayed"])
        conflict = await self.tool("robot_arm_move", {**args, "x": .7})
        self.assertEqual(conflict["error"], "request_id_conflict")
        denied = await self.tool("robot_arm_move", self.args("hand2", "right"))
        self.assertIn("unresolved_sonic_arm_motion", denied["error"])
        self.assertEqual(len([call for call in self.sonic.calls if call["op"] == "arm_move"]), 1)


if __name__ == "__main__":
    unittest.main()
