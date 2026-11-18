import socket
import struct
import tempfile
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest.mock import Mock

from agent_harness.arm_mode import ArmModeBridge, ModeOutletClient


class ArmStepDatagramTests(unittest.TestCase):
    def test_step_query_and_cancel_use_the_same_sequence_and_separate_ipc_kinds(self):
        command = struct.Struct("<IHHIIQffffHHI")
        status = struct.Struct("<IHHQQQIIqqBBHhh")
        magic, version = 0x47314E42, 4
        owner, sequence = 0x0123456789ABCDEF, 138
        with tempfile.TemporaryDirectory() as directory, socket.socket(
                socket.AF_UNIX, socket.SOCK_DGRAM) as server, ThreadPoolExecutor(max_workers=1) as worker:
            path = str(Path(directory) / "fake.sock")
            server.bind(path)
            server.settimeout(2)
            client = ModeOutletClient(path)
            for kind, flag, expected in ((11, 1024, "executing"), (12, 2048, "finished"),
                                          (13, 4096, "interrupted"), (12, 4096 | 8192, "interrupted"),
                                          (12, 0, None)):
                with self.subTest(kind=kind, flag=flag):
                    axes = (0.03, -0.04, 5, 0) if kind == 11 else (0, 0, 0, 0)
                    future = worker.submit(client.request, kind, owner, sequence=sequence, axes=axes)
                    packet, address = server.recvfrom(100)
                    fields = command.unpack(packet)
                    self.assertEqual(fields[:6], (magic, version, kind, 48, owner >> 32, sequence))
                    for actual, value in zip(fields[6:10], axes):
                        self.assertAlmostEqual(actual, value, places=6)
                    self.assertEqual(fields[10:], (0, 0, owner & 0xffffffff))
                    reply = status.pack(magic, version, 64, 11, 1, sequence, 32 | 256 | 512 | flag,
                                        0, 0, 0, 2, 1, 3, 501, 1)
                    server.sendto(reply, address)
                    result = future.result(timeout=1)
                    self.assertEqual(result["step_status"], expected)
                    self.assertEqual(result["stop_unconfirmed"], bool(flag & 8192))
                    self.assertEqual(result["mode"], (501, 1))
                    self.assertTrue(result["inhibited"] and result["reserved"])
            for sink, reply_sequence in ((1, sequence), (2, sequence - 1)):
                with self.subTest(sink=sink, reply_sequence=reply_sequence):
                    future = worker.submit(client.request, 12, owner, sequence=sequence)
                    _, address = server.recvfrom(100)
                    server.sendto(status.pack(magic, version, 64, 11, 1, reply_sequence, 32 | 2048,
                                              0, 0, 0, sink, 1, 3, 501, 0), address)
                    self.assertIsNone(future.result(timeout=1))


class ArmStepBridgeTests(unittest.TestCase):
    owner = "arm_session_a"

    def setUp(self):
        self.arm_state = "released"
        self.boot = 11
        self.phase = 0
        self.mode_id = (501, 0)
        self.sequence = 1
        self.arm_available = True
        self.trajectory = {"active": False}
        self.step_status = None
        self.events = []
        arm = Mock()
        arm.request.side_effect = self.arm_request
        self.mode = Mock()
        self.mode.request.side_effect = self.mode_request
        self.lidar = Mock()
        self.lidar.clear_for_arm.return_value = {"ok": True}
        self.service = ArmModeBridge(arm, self.lidar, self.mode)

    def arm_request(self, request):
        op = request["op"]
        self.events.append(op)
        if op == "arm_engage":
            self.arm_state = "holding"
        elif op == "arm_release":
            self.arm_state = "released"
        return {"ok": True, "accepted": True, "arm": {
            "state": self.arm_state, "engaged": self.arm_state != "released", "trajectory": self.trajectory,
            "weight": float(self.arm_state != "released"), "fault": "",
            "handback_confirmed": self.arm_state == "released",
            "controller": {"arm_regular_reserved": self.phase == 3, "arm_sdk_available": self.arm_available,
                           "sink": "loco",
                           "fsm_id": self.mode_id[0], "fsm_mode": self.mode_id[1]}}}

    def mode_request(self, kind, owner=0, sequence=None, axes=None):
        self.events.append(kind)
        accepted = True
        if kind == 7:
            self.original_mode = self.mode_id
            self.outlet_owner = owner
            self.phase = 1
        elif kind == 8:
            self.phase, self.mode_id = 3, (501, 0)
        elif kind == 9:
            self.phase, self.mode_id = 0, self.original_mode
        elif kind == 11:
            accepted = (self.phase == 3 and self.mode_id in ((501, 0), (501, 1)) and
                        owner == self.outlet_owner and self.arm_state in ("holding", "moving"))
            self.step_status = "executing" if accepted else None
        elif kind == 13:
            self.step_status = "interrupted"
        return {"boot": self.boot, "accepted": accepted, "phase": self.phase, "error": "",
                "mode": self.mode_id, "controller_state": 1, "reserved": self.phase == 3,
                "inhibited": self.phase != 0, "step_status": self.step_status}

    def engage(self):
        self.assertTrue(self.service.request({"op": "arm_engage", "owner": self.owner})["accepted"])
        state = self.service.request({"op": "arm_state", "owner": self.owner})
        self.sequence = state["arm_step_sequence"]
        return state["arm_reservation_id"]

    def step(self, reservation, **overrides):
        return self.service.request({"op": "arm_step", "owner": self.owner, "reservation_id": reservation,
                                     "id": self.sequence, "forward_m": 0.03, "left_m": -0.04, "turn_deg": 5,
                                     **overrides})

    def test_owner_and_reservation_are_needed_to_start_steps(self):
        self.assertFalse(self.step("stale").get("accepted"))
        reservation = self.engage()
        self.assertNotIn("arm_reservation_id", self.service.request({"op": "arm_state", "owner": "other"}))
        for overrides in ({"owner": "arm_other"}, {"reservation_id": "stale"}, {"reservation_id": None}):
            with self.subTest(overrides=overrides):
                self.assertFalse(self.step(reservation, **overrides).get("accepted"))
        self.assertNotIn(11, self.events)
        self.assertTrue(self.step(reservation)["accepted"])

    def test_state_only_reports_step_credentials_while_this_session_controls_an_available_arm(self):
        self.engage()
        for key, value in (("mode_id", (802, 0)), ("phase", 4), ("arm_available", False),
                           ("arm_state", "engaging"), ("arm_state", "released"),
                           ("trajectory", {"active": True, "owner": "other"})):
            with self.subTest(key=key, value=value):
                previous = getattr(self, key)
                setattr(self, key, value)
                state = self.service.request({"op": "arm_state", "owner": self.owner})
                setattr(self, key, previous)
                self.assertNotIn("arm_reservation_id", state)
                self.assertNotIn("arm_step_sequence", state)
        self.assertNotIn(11, self.events)

    def test_both_arm_holding_and_moving_allow_steps_in_regular_submode_one(self):
        for source, arm_state in (((501, 0), "holding"), ((802, 0), "moving")):
            with self.subTest(source=source, arm_state=arm_state):
                self.mode_id = source
                reservation = self.engage()
                self.arm_state, self.mode_id = arm_state, (501, 1)
                self.trajectory = {"active": arm_state == "moving", "owner": self.owner}
                state = self.service.request({"op": "arm_state", "owner": self.owner})
                self.assertEqual(state["arm_reservation_id"], reservation)
                self.sequence = state["arm_step_sequence"]
                self.assertTrue(self.step(reservation)["accepted"])
                native = self.mode.request.call_args
                self.assertEqual(native.args, (11, self.outlet_owner))
                self.assertEqual(native.kwargs, {"sequence": self.sequence, "axes": (0.03, -0.04, 5, 0)})
                self.step_status = "finished"
                query = self.service.request({"op": "arm_step_query", "owner": self.owner,
                                              "reservation_id": reservation, "id": self.sequence})
                self.assertEqual(query["status"], "finished")
                handback = self.service.request({"op": "arm_release", "owner": self.owner})
                self.assertTrue(handback["released"])
                self.assertEqual(handback["restored_mode"], source)
        self.assertEqual(self.events.count(11), 2)
        self.assertEqual(self.lidar.clear_for_arm.call_count, 2)

    def test_old_boot_feedback_is_unknown_and_recovery_only_queries_the_same_step(self):
        reservation = self.engage()
        self.boot += 1
        unknown = self.step(reservation)
        self.assertTrue(unknown["outcome_unknown"])
        self.assertFalse(self.step(reservation, id=self.sequence + 1)["accepted"])
        self.boot -= 1
        self.step_status = "finished"
        query = self.service.request({"op": "arm_step_query", "owner": self.owner,
                                      "reservation_id": reservation, "id": self.sequence})
        self.assertEqual(query["status"], "finished")
        self.assertEqual(self.events.count(11), 1)
        self.assertEqual(self.mode.request.call_args.kwargs["sequence"], self.sequence)

    def test_official_outlet_refusal_after_a_mode_change_is_terminal(self):
        reservation = self.engage()
        self.mode_id = (802, 0)
        refusal = self.step(reservation)
        self.assertFalse(refusal["accepted"])
        self.assertFalse(refusal["dispatched"])

    def test_start_validates_numeric_inputs_before_writing_a_datagram(self):
        reservation = self.engage()
        for override in ({"forward_m": 0.08, "left_m": 0.08}, {"turn_deg": 11}, {"turn_deg": float("nan")},
                         {"id": -1}, {"id": True}, {"id": 1 << 64}, {"left_m": "0.02"},
                         {"forward_m": 0, "left_m": 0, "turn_deg": 0}):
            with self.subTest(override=override):
                self.assertFalse(self.step(reservation, **override)["dispatched"])
        self.assertNotIn(11, self.events)

    def test_owner_wide_stop_cancels_the_active_step(self):
        reservation = self.engage()
        self.assertTrue(self.step(reservation)["accepted"])
        self.events.clear()
        self.service.request({"op": "arm_cancel", "owner": self.owner, "reason": "robot_stop"})
        self.assertEqual(self.events, [13, "arm_cancel"])
        self.assertEqual(self.mode.request.call_args.kwargs["sequence"], self.sequence)

    def test_release_cancels_a_step_before_restoring_locomotion(self):
        reservation = self.engage()
        self.assertTrue(self.step(reservation)["accepted"])
        self.events.clear()
        self.assertTrue(self.service.request({"op": "arm_release", "owner": self.owner})["released"])
        self.assertLess(self.events.index(13), self.events.index(9))
        self.assertFalse(self.step(reservation).get("accepted"))

    def test_restoring_or_stale_reservation_cannot_move_the_base(self):
        reservation = self.engage()
        release_started, complete_release = threading.Event(), threading.Event()

        def wait_for_release(request):
            if request["op"] == "arm_release":
                release_started.set()
                self.assertTrue(complete_release.wait(2))
            return self.arm_request(request)

        self.service.arm.request.side_effect = wait_for_release
        with ThreadPoolExecutor(max_workers=1) as worker:
            future = worker.submit(self.service.request, {"op": "arm_release", "owner": self.owner})
            try:
                self.assertTrue(release_started.wait(1))
                self.assertFalse(self.step(reservation)["accepted"])
            finally:
                complete_release.set()
            self.assertTrue(future.result(timeout=1)["released"])
        fresh_reservation = self.engage()
        self.assertNotEqual(reservation, fresh_reservation)
        self.assertFalse(self.step(reservation)["accepted"])
        self.assertNotIn(11, self.events)
