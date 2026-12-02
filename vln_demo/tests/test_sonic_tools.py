from __future__ import annotations

import json
import math
import os
import unittest
from unittest.mock import MagicMock, patch

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import catalogue, validate
from agent_harness.sonic_outlet import request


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
                    "requests": self.requests, "hands": self.hands, **self.capabilities}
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
        reached = await self.tool("robot_query", {"request_id": "hand1"})
        self.assertTrue(reached["completed"])
        self.assertEqual(reached["feedback"]["feedback_source"], "joint_fk")
        self.assertNotIn("arm_submit", [call.get("op") for call in self.bridge_requests])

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
