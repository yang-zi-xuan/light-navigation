"""DFQ command dispatch, explicit hold, and index-clearance tests."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import tempfile
import threading
import unittest
from unittest.mock import patch

import numpy as np
from agent_harness import inspire_dfq_index_plan as index_plan
from agent_harness.inspire_dfq_control import InspireDFQController
from agent_harness.inspire_hand_protocol import InspireHandError
from test_inspire_hand_control import FakeHand


class DFQHand(FakeHand):
    def __init__(self, follows=True):
        super().__init__(follows=follows)
        self.data.update(positions=[100] * 6, angle_targets=[100] * 6,
                         statuses=[255] * 6, current_ma=[0] * 6)
        self.angle_callback = lambda hand: hand.data.update(statuses=[255, 2, 255, 255, 255, 255])

    def read_move_state(self):
        state = self.read_state()
        return {key: state[key] for key in ("positions", "force_limits", "speed_settings",
                                            "errors", "statuses", "temperatures_c")}

    def read_force_limits(self):
        self.events.append(("read_forces",))
        return self.data["force_limits"]

    def read_speed_settings(self):
        return self.data["speed_settings"]

    def write_axis_speed(self, axis, value):
        self.events.append(("axis_speed", axis, value))
        self.data["speed_settings"][axis] = value

    def write_axis_force(self, axis, value):
        self.events.append(("axis_force", axis, value))
        self.data["force_limits"][axis] = value

    def write_axis_angle(self, axis, angle):
        self.events.append(("axis_angle", axis, angle))
        self.data["angle_targets"][axis] = angle
        if self.follows:
            self.data["positions"][axis] = angle
            self.data["statuses"][axis] = 2
        self.angle_written.set()


class DFQControllerTests(unittest.TestCase):
    def controller(self, hand, directory):
        return InspireDFQController(right_port=str(Path(directory) / "fake-right"),
                                    actuate=True, state_dir=directory,
                                    protocol_factory=lambda *args: hand)

    def move(self, controller):
        return controller.move("attempt", "test", "right", [100, 150, 100, 100, 100, 100], .5)

    def assert_sent(self, result):
        self.assertTrue(result["ok"], result)
        self.assertTrue(result["dispatched"], result)
        self.assertTrue(result["angle_acknowledged"], result)
        self.assertEqual("sent", result["status"])
        self.assertIsNone(result["reached"])
        self.assertFalse(result["outcome_unknown"])

    def index_hand(self, positions, follows=True):
        hand = DFQHand(follows=follows)
        hand.data.update(positions=list(positions), angle_targets=list(positions),
                         force_limits=[100] * 6, speed_settings=[100] * 6, statuses=[2] * 6)
        return hand

    def configured_controller(self, directory, left=None, right=None):
        hands = {"left": left, "right": right}
        return InspireDFQController(
            left_port=str(Path(directory) / "fake-left") if left is not None else None,
            right_port=str(Path(directory) / "fake-right") if right is not None else None,
            actuate=True, state_dir=directory, finger_force=500,
            protocol_factory=lambda side, port, hand_id: hands[side])

    def test_single_axis_raises_only_the_addressed_finger_force_after_angle_ack(self):
        left = self.index_hand([1000] * 6)
        right = self.index_hand([1000] * 6)
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, left, right) as controller:
            self.assertEqual([], left.events + right.events)
            self.assertTrue(controller.state("both")["ok"])
            for hand in (left, right):
                self.assertTrue(all(event[0] in ("read", "read_forces") for event in hand.events))
            # A retained target on a different axis must not move or block this finger.
            left.data["angle_targets"][0] = 700
            for side, hand, finger, axis in (("left", left, "ring", 1), ("right", right, "thumb_rotation", 5)):
                with self.subTest(side=side, finger=finger):
                    result = controller.move_axis(side, "test", side, finger, 900, .5)
                    self.assert_sent(result)
                    expected = [100] * 6
                    expected[axis] = 500
                    self.assertEqual(expected, hand.data["force_limits"])
                    self.assertEqual([("axis_force", axis, 500)],
                                     [event for event in hand.events if event[0] in ("forces", "axis_force")])
                    force_write = hand.events.index(("axis_force", axis, 500))
                    angle_write = hand.events.index(("axis_angle", axis, 900))
                    self.assertLess(angle_write, force_write)
                    self.assertIn(("read_forces",), hand.events[force_write + 1:])
            self.assertEqual(700, left.data["angle_targets"][0])
            self.assertEqual(1000, left.data["positions"][0])

    def test_whole_hand_sets_all_six_force_limits_on_each_hand(self):
        left = self.index_hand([1000] * 6)
        right = self.index_hand([1000] * 6)
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, left, right) as controller:
            for side, hand in (("left", left), ("right", right)):
                with self.subTest(side=side):
                    hand.data["force_limits"] = [500, 100, 600, 100, 100, 100]
                    moved = controller.move(side, "test", side, [900] * 6, .5)
                    self.assert_sent(moved)
                    writes = [event for event in hand.events if event[0] in ("forces", "axis_force", "angles")]
                    self.assertEqual([("forces", [500, 100, 500, 100, 100, 100]),
                                      ("angles", [900] * 6), ("forces", [500] * 6)], writes)
                    self.assertEqual([500] * 6, hand.data["force_limits"])
                    self.assertEqual([100] * 6, hand.data["speed_settings"])
                    if side == "left":
                        self.assertEqual([100] * 6, right.data["force_limits"])
                    hand.events.clear()
                    moved = controller.move(side + "-again", "test", side, [850] * 6, .5)
                    self.assert_sent(moved)
                    self.assertFalse(any(e[0] in ("forces", "axis_force") for e in hand.events))

    def test_wrong_force_readback_prevents_angle_writes(self):
        class HandIgnoringForceWrite(DFQHand):
            def write_axis_force(self, axis, value):
                self.events.append(("axis_force", axis, value))

        hand = HandIgnoringForceWrite()
        hand.data.update(force_limits=[600] * 6, speed_settings=[100] * 6)
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, right=hand) as controller:
            result = controller.move_axis("bad-force", "test", "right", "ring", 50, .5)
            self.assertFalse(result["ok"], result)
            self.assertFalse(result["dispatched"], result)
            self.assertIn(("axis_force", 1, 500), hand.events)
            self.assertFalse(any(event[0] in ("axis_angle", "angles") for event in hand.events))

    def test_lost_angle_ack_never_raises_force_on_the_retained_target(self):
        hand = self.index_hand([1000] * 6)
        hand.data["angle_targets"][4] = 650
        hand.angle_error = InspireHandError("serial_timeout", dispatched=True, outcome_unknown=True)
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, left=hand) as controller:
            result = controller.move("curl", "test", "left", [900] * 6, .5)
            self.assertTrue(result["outcome_unknown"], result)
            self.assertFalse(result["angle_acknowledged"])
            self.assertEqual([("angles", [900] * 6)], hand.writes())
            self.assertEqual([100] * 6, hand.data["force_limits"])
            hand.angle_error = None
            self.assert_sent(controller.move("new-curl", "test", "left", [800] * 6, .5))
            self.assertEqual([("angles", [900] * 6), ("angles", [800] * 6),
                              ("forces", [500] * 6)], hand.writes())

    def test_force_increase_failure_after_angle_ack_preserves_dispatch_receipt(self):
        hand = self.index_hand([100] * 6, follows=False)
        hand.write_axis_force = lambda axis, value: hand.events.append(("axis_force", axis, value))
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, right=hand) as controller:
            request = ("curl", "test", "right", "ring", 50, .5)
            result = controller.move_axis(*request)
            self.assertFalse(result["ok"], result)
            self.assertTrue(result["dispatched"], result)
            self.assertTrue(result["angle_acknowledged"], result)
            self.assertIsNone(result["reached"])
            self.assertEqual(result, controller.move_axis(*request))
            self.assertEqual([("axis_angle", 1, 50), ("axis_force", 1, 500)],
                             [event for event in hand.events if event[0] in ("axis_angle", "axis_force")])
            del hand.write_axis_force
            self.assert_sent(controller.move_axis("next", "test", "right", "ring", 70, .5))

    def test_stop_neutralizes_settled_thumb_offset_before_force_increase(self):
        hand = self.index_hand([298, 298, 296, 1000, 987, 686])
        hand.data["angle_targets"][5] = 701
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, left=hand) as controller:
            held = controller.stop_axis("stop-thumb", "test", "left", "thumb_rotation")
            self.assertTrue(held["physical_hold_confirmed"], held)
            self.assertEqual(686, hand.data["angle_targets"][5])
            self.assertEqual([100] * 6, hand.data["force_limits"])
            moved = controller.move_axis("change-thumb", "test", "left", "thumb_rotation", 686, .5)
            self.assert_sent(moved)
            writes = [e for e in hand.events if e[0] in ("axis_angle", "axis_force", "forces")]
            self.assertEqual([("axis_angle", 5, 686), ("axis_angle", 5, 686), ("axis_force", 5, 500)], writes)
            self.assertEqual([100, 100, 100, 100, 100, 500], hand.data["force_limits"])

    def test_stops_preserve_current_thresholds_on_both_hands(self):
        left = self.index_hand([1000] * 6)
        right = self.index_hand([1000] * 6)
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, left, right) as controller:
            for side, hand in (("left", left), ("right", right)):
                original = [100, 500, 100, 500, 100, 500]
                hand.data["force_limits"] = list(original)
                for finger in ("middle", "ring"):
                    held = controller.stop_axis(side + finger, "test", side, finger)
                    self.assertTrue(held["physical_hold_confirmed"], held)
                held = controller.stop(side, "test", side)
                self.assertTrue(held["physical_hold_confirmed"], held)
                self.assertEqual(original, hand.data["force_limits"])
                self.assertFalse(any(event[0] in ("forces", "axis_force") for event in hand.events))

    def test_index_detour_sets_force_for_each_step_only_when_it_moves_that_finger(self):
        hand = self.index_hand([5, 0, 0, 225, 339, 222])
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, right=hand) as controller:
            result = controller.move_axis("open", "test", "right", "index", 260, .5)
            self.assert_sent(result)
            self.assertGreater(len(result["completed_steps"]), 0)
            self.assertFalse(hand.writes("forces"))
            writes = [e for e in hand.events if e[0] in ("axis_force", "axis_angle")]
            limits = [100] * 6
            for index, (operation, axis, value) in enumerate(writes):
                if operation == "axis_force":
                    self.assertEqual(500, value)
                    self.assertGreater(index, 0)
                    self.assertEqual(("axis_angle", axis), writes[index - 1][:2])
                    limits[axis] = value
            self.assertEqual(limits, hand.data["force_limits"])

    def test_index_opens_after_confirming_thumb_clearance(self):
        hand = self.index_hand([5, 0, 0, 225, 339, 222])
        write_axis = hand.write_axis_angle

        def follow_thumb_only(axis, angle):
            hand.follows = axis != 3
            write_axis(axis, angle)
            # A pending pinky motion continues independently of thumb clearance.
            if axis != 3:
                hand.data["positions"][0] = 90

        hand.write_axis_angle = follow_thumb_only
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            request = ("open", "test", "right", "index", 260, .5)
            result = controller.move_axis(*request)
            self.assert_sent(result)
            self.assertIn(result["completed_steps"][0]["finger"], ("thumb_bend", "thumb_rotation"))
            self.assertNotIn("index", [step["finger"] for step in result["completed_steps"]])
            self.assertEqual("index", result["planned_steps"][-1]["finger"])
            self.assertEqual(225, hand.data["positions"][3])
            self.assertEqual(260, hand.data["angle_targets"][3])
            self.assertEqual(result, controller.move_axis(*request))
            writes = [event for event in hand.events if event[0] == "axis_angle"]
            self.assertEqual(len(result["planned_steps"]), len(writes))
            self.assertEqual(("axis_angle", 3, 260), writes[-1])
            self.assertFalse(hand.writes())

    def test_index_opens_from_recorded_tucked_right_hand(self):
        hand = self.index_hand([3, 1, 0, 165, 171, 226])
        hand.data.update(angle_targets=[0, 0, 0, 1000, 0, 1000], statuses=[2, 2, 2, 255, 2, 255])
        # On the robot the thumb settled 2 and 13 units short of its two targets.
        observed_offsets = {4: 2, 5: 13}
        write_axis = hand.write_axis_angle

        def settle_short_of_thumb_target(axis, target):
            write_axis(axis, target)
            if axis in observed_offsets:
                hand.data["positions"][axis] = max(0, target - observed_offsets[axis])

        hand.write_axis_angle = settle_short_of_thumb_target
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move_axis("open-right-index", "test", "right", "index", 1000, 2)
            self.assert_sent(result)
            writes = [event for event in hand.events if event[0] == "axis_angle"]
            self.assertEqual([("axis_angle", 3, 1000)], [event for event in writes if event[1] == 3])
            self.assertEqual(("axis_angle", 3, 1000), writes[-1])
            self.assertFalse(hand.writes("angles"))
            confirmed = result["completed_steps"]
            self.assertGreater(len(confirmed), 0)
            self.assertEqual(len(confirmed), len(writes) - 1)
            for step, (_, axis, target) in zip(confirmed, writes[:-1]):
                self.assertIn(axis, (4, 5))
                self.assertEqual("thumb_bend" if axis == 4 else "thumb_rotation", step["finger"])
                self.assertEqual(max(0, target - observed_offsets[axis]), step["position"])

    def test_thumb_timeout_expires_the_index_plan_before_the_index_step(self):
        hand = self.index_hand([5, 0, 0, 225, 339, 222], follows=False)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            request = ("open", "test", "right", "index", 260, .5)
            result = controller.move_axis(*request)
            self.assertEqual("target_not_reached", result["error"])
            self.assertEqual("expired", result["status"])
            self.assertFalse(result["outcome_unknown"])
            self.assertFalse(result["reached"])
            self.assertIn(result["finger"], ("thumb_bend", "thumb_rotation"))
            self.assertEqual([], result["completed_steps"])
            self.assertEqual(225, hand.data["angle_targets"][3])
            self.assertEqual(result, controller.move_axis(*request))
            writes = [event for event in hand.events if event[0] == "axis_angle"]
            self.assertEqual(1, len(writes))
            hand.follows = True
            result = controller.move_axis("curl", "test", "right", "pinky", 100, .5)
            self.assert_sent(result)

    def test_pinky_command_supersedes_an_index_plan_during_thumb_clearance(self):
        hand = self.index_hand([5, 0, 0, 225, 339, 222], follows=False)
        request = ("open", "test", "right", "index", 260, 3.0)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            with ThreadPoolExecutor(max_workers=1) as pool:
                pending = pool.submit(controller.move_axis, *request)
                self.assertTrue(hand.angle_written.wait(2))
                hand.follows = True
                replacement = controller.move_axis("curl", "test", "right", "pinky", 100, .5)
                self.assert_sent(replacement)
                original = pending.result(timeout=2)
            self.assertEqual("superseded", original["status"])
            self.assertFalse(original["reached"])
            self.assertFalse(original["outcome_unknown"])
            self.assertEqual([], original["completed_steps"])
            self.assertEqual(original, controller.move_axis(*request))
            first, second = [event for event in hand.events if event[0] == "axis_angle"]
            self.assertIn(first[1], (4, 5))
            self.assertEqual(original["planned_steps"][0]["target"], first[2])
            self.assertEqual(("axis_angle", 0, 100), second)
            self.assertEqual(225, hand.data["angle_targets"][3])
            self.assertFalse(hand.writes())

    def test_index_writes_only_its_own_target_on_clear_path(self):
        hand = self.index_hand([152, 0, 0, 220, 988, 325])
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move_axis("open", "test", "right", "index", 1000, .5)
            self.assert_sent(result)
            self.assertEqual([("axis_angle", 3, 1000)], [e for e in hand.events if e[0] == "axis_angle"])

    def test_index_rejects_blocked_path_without_writes(self):
        hand = self.index_hand([5, 0, 0, 225, 339, 222])
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move_axis("close", "test", "right", "index", 220, .5)
            self.assertEqual("index_path_blocked", result["error"])
            self.assertFalse(result["dispatched"])
            self.assertFalse(any(e[0] == "axis_angle" for e in hand.events))

    def test_thumb_escape_rejects_deeper_overlap_uncleared_endpoint_or_reentry(self):
        # Six samples along a thumb extension. The small boxes report a dip
        # in penetration before separating. Distances below are in millimetres.
        axis = index_plan.THUMB_BEND
        start = [0, 0, 0, 165, 950, 226]
        small_boxes = [-5, -6, -3, -1, 2, 5]
        cases = (
            ("whole links approach first", small_boxes, [-8, -9, -6, -4, -2, 2]),
            ("whole links never clear", small_boxes, [-8, -7, -6, -4, -2, 1]),
            ("small boxes reenter after clearing", [-5, -6, -3, 2, -1, 5], [-8, -7, -6, -4, -2, 2]),
            ("small boxes reenter before full clearance", [-5, -6, -3, .6, -.5, 5], [-8, -7, -6, -4, -2, 2]),
        )
        with patch.object(index_plan, "_geometry") as get_geometry:
            geometry = get_geometry.return_value
            geometry.pairs = {axis: (None, None, None, ((4, 6),))}
            for name, small, whole in cases:
                with self.subTest(name=name):
                    geometry.margins.return_value = np.array(small)[:, None] / 1000
                    geometry.link_face_gaps.return_value = np.array(whole) / 1000
                    self.assertFalse(index_plan.finger_step_clear("right", start, axis, 1000))

    def test_acknowledged_final_write_returns_without_feedback_polling(self):
        hand = DFQHand(follows=False)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            self.assert_sent(self.move(controller))
            self.assertEqual(100, hand.data["positions"][1])
            self.assertEqual(150, hand.data["angle_targets"][1])
            self.assertEqual(1, len(hand.writes("angles")))
            angle_write = hand.events.index(("angles", hand.data["angle_targets"]))
            self.assertNotIn(("read",), hand.events[angle_write + 1:])

    def test_protection_status_wins_over_ff_on_other_axes(self):
        hand = DFQHand()
        hand.data["statuses"][1] = 5
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = self.move(controller)
            self.assertEqual("hand_protection_active", result["error"])
            self.assertFalse(result["dispatched"])
            self.assertEqual([], hand.writes())

    def test_single_axis_can_move_over_the_full_protocol_range(self):
        hand = DFQHand()
        hand.data.update(force_limits=[100] * 6, speed_settings=[100] * 6)
        hand.data["positions"][5] = hand.data["angle_targets"][5] = 0
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            rejected = controller.move_axis("over", "test", "right", "thumb_rotation", 1001)
            self.assertEqual("invalid_axis_target", rejected["error"])
            self.assertFalse(rejected["dispatched"])
            accepted = controller.move_axis("boundary", "test", "right", "thumb_rotation", 1000)
            self.assert_sent(accepted)
            self.assertEqual([("axis_angle", 5, 1000)], [e for e in hand.events if e[0] == "axis_angle"])

    def test_whole_hand_move_accepts_retained_settled_thumb_rotation(self):
        hand = DFQHand()
        hand.data["statuses"][5] = 2
        hand.data["angle_targets"][5] = 116

        def retain_settled_rotation(fake):
            fake.data["positions"][5] = 100
            fake.data["statuses"][5] = 2

        hand.angle_callback = retain_settled_rotation
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            targets = [1000, 1000, 1000, 1000, 1000, 116]
            result = controller.move("open", "test", "right", targets, .5)
            self.assert_sent(result)
            self.assertEqual([("angles", targets)], hand.writes("angles"))

    def test_whole_hand_send_leaves_explicit_hold_to_the_caller(self):
        hand = self.index_hand([100] * 6, follows=False)
        first = [100, 150, 100, 100, 100, 701]
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            self.assert_sent(controller.move("spread", "test", "right", first, .5))
            self.assert_sent(controller.move_axis("curl", "test", "right", "pinky", 60, .5))
            self.assertEqual([60, 150, 100, 100, 100, 701], hand.data["angle_targets"])
            self.assertEqual([("angles", first)], hand.writes("angles"))
            self.assertTrue(controller.stop("stop", "test", "right")["physical_hold_confirmed"])
            self.assertEqual([100] * 6, hand.data["angle_targets"])

    def test_single_axis_send_replaces_previous_target_before_it_arrives(self):
        hand = self.index_hand([100] * 6, follows=False)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            self.assert_sent(controller.move_axis("first", "test", "right", "pinky", 50, .5))
            self.assert_sent(controller.move_axis("next", "test", "right", "pinky", 80, .5))
            self.assertEqual(100, hand.data["positions"][0])
            self.assertEqual([("axis_angle", 0, 50), ("axis_angle", 0, 80)],
                             [event for event in hand.events if event[0] == "axis_angle"])

    def test_replaying_an_id_after_a_replacement_never_resends_its_old_target(self):
        hand = self.index_hand([100] * 6, follows=False)
        request = ("first", "test", "right", [90] * 6, 3.0)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            first = controller.move(*request)
            self.assert_sent(first)
            self.assert_sent(controller.move_axis("next", "test", "right", "pinky", 60, .5))
            self.assertEqual(first, controller.move(*request))
            conflict = controller.move("first", "test", "right", [89] * 6, 3.0)
            self.assertEqual("request_id_conflict", conflict["error"])
            self.assertEqual([("angles", [90] * 6)], hand.writes("angles"))
            self.assertEqual(60, hand.data["angle_targets"][0])

    def test_explicit_stop_keeps_priority_over_a_new_motion(self):
        hand = self.index_hand([100] * 6, follows=False)
        sent, hold_sent, finish_stop = threading.Event(), threading.Event(), threading.Event()

        def after_angles_write(fake):
            if fake.data["angle_targets"] == [100] * 6:
                hold_sent.set()
                finish_stop.wait(2)
            else:
                sent.set()

        hand.angle_callback = after_angles_write
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            with ThreadPoolExecutor(max_workers=2) as pool:
                pending = pool.submit(controller.move, "first", "test", "right", [85] * 6, 3.0)
                self.assertTrue(sent.wait(2))
                stop = pool.submit(controller.stop, "stop", "test", "right")
                try:
                    self.assertTrue(hold_sent.wait(2))
                    blocked = controller.move_axis("next", "test", "right", "pinky", 60, .5)
                    self.assertFalse(blocked["dispatched"], blocked)
                finally:
                    finish_stop.set()
                self.assertTrue(stop.result(timeout=2)["physical_hold_confirmed"])
                self.assert_sent(pending.result(timeout=2))
            self.assertEqual([("angles", [85] * 6), ("angles", [100] * 6)], hand.writes("angles"))
            self.assertFalse(any(event[0] == "axis_angle" for event in hand.events))

    def test_legacy_whole_hand_timeout_allows_a_new_command_after_restart(self):
        hand = self.index_hand([1000, 298, 297, 1000, 994, 686])
        hand.data["angle_targets"][5] = 701
        with tempfile.TemporaryDirectory() as directory:
            args = dict(request_id="legacy", reason="test", side="right",
                        angles=[300, 300, 300, 1000, 1000, 745], duration_s=4.0)
            with self.controller(hand, directory) as controller:
                controller._begin("legacy", controller._signature("dfq_move", args), "right")
                legacy = controller._save("legacy", {
                    "ok": False, "accepted": True, "side": "right", "dispatched": True,
                    "status": "outcome_unknown", "outcome_unknown": True, "reached": False,
                    "error": "target_not_reached", "start_positions": [1000] * 6, "target": args["angles"],
                    "positions": list(hand.data["positions"]), "hold_confirmed": False})
            with self.controller(hand, directory) as restarted:
                result = restarted.move_axis("curl", "test", "right", "pinky", 300, .5)
                self.assert_sent(result)
                self.assertEqual(701, hand.data["angle_targets"][5])
                self.assertEqual(legacy, restarted.move(**args))
                self.assertEqual([], hand.writes("angles"))
                self.assertEqual([("axis_angle", 0, 300)],
                                 [event for event in hand.events if event[0] == "axis_angle"])

    def test_lost_write_ack_does_not_block_a_new_request_after_restart(self):
        hand = DFQHand()
        hand.angle_error = InspireHandError("serial_timeout", dispatched=True, outcome_unknown=True)
        with tempfile.TemporaryDirectory() as directory:
            with self.controller(hand, directory) as controller:
                old = self.move(controller)
                self.assertTrue(old["outcome_unknown"], old)
            hand.angle_error = None
            with self.controller(hand, directory) as restarted:
                self.assertEqual(old, self.move(restarted))
                self.assert_sent(restarted.move_axis("curl", "test", "right", "pinky", 60, .5))
                self.assertEqual(old, restarted.query("attempt"))
                self.assertEqual(1, len(hand.writes("angles")))
                self.assertEqual([("axis_angle", 0, 60)], [e for e in hand.events if e[0] == "axis_angle"])

    def test_prior_thumb_hold_errors_do_not_gate_or_change_a_new_request(self):
        hand = self.index_hand([891, 917, 920, 930, 796, 618])
        hand.data.update(angle_targets=[891, 917, 920, 930, 796, 500], statuses=[255] * 6,
                         speed_settings=[1000] * 6, force_limits=[500] * 5 + [259],
                         current_ma=[0, 0, 0, 0, 0, 3])
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, left=hand) as controller:
            old = {}
            for rid, target, observed in (("z-first", 672, 657), ("a-last", 638, 623)):
                controller._begin(rid, rid, "left")
                old[rid] = controller._save(rid, dict(ok=False, accepted=True, side="left", finger="thumb_rotation",
                    status="outcome_unknown", dispatched=True, outcome_unknown=True, physical_hold_confirmed=False,
                    error="target_not_reached", hold_target=target, positions=[891, 917, 920, 930, 796, observed]))
            state = controller.state("left")["hands"]["left"]
            self.assertIsNone(state.get("motion_blocker"))
            self.assertEqual(100, state["configured_speed_limit"])
            moved = controller.move_axis("curl", "test", "left", "pinky", 150)
            self.assert_sent(moved)
            self.assertEqual(moved, controller.move_axis("curl", "test", "left", "pinky", 150))
            self.assertEqual(500, hand.data["angle_targets"][5])
            self.assertEqual(259, hand.data["force_limits"][5])
            self.assertEqual([("axis_speed", 0, 100), ("axis_angle", 0, 150)],
                             [e for e in hand.events if e[0].startswith("axis_")])
            self.assert_sent(controller.move_axis("thumb", "test", "left", "thumb_rotation", 460))
            self.assertEqual(460, hand.data["angle_targets"][5])
            self.assertEqual(500, hand.data["force_limits"][5])
            self.assertEqual(old, {rid: controller.query(rid) for rid in old})

    def test_axis_stop_applies_limits_only_on_its_finger(self):
        hand = self.index_hand([100] * 6)
        hand.data.update(speed_settings=[1000] * 6, force_limits=[150] * 6, statuses=[255] * 6)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.stop_axis("hold", "test", "right", "thumb_rotation")
            self.assertTrue(result["physical_hold_confirmed"], result)
            self.assertEqual([1000] * 5 + [100], hand.data["speed_settings"])
            self.assertEqual([150] * 5 + [100], hand.data["force_limits"])
            self.assertEqual([("axis_speed", 5, 100), ("axis_force", 5, 100), ("axis_angle", 5, 100)],
                             [e for e in hand.events if e[0].startswith("axis_")])

    def test_thumb_command_sends_even_when_old_position_equals_the_new_goal(self):
        hand = self.index_hand([100] * 6, follows=False)
        hand.data["statuses"][5] = 255
        hand.data["current_ma"][5] = 9
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            self.assert_sent(controller.move_axis("send", "test", "right", "thumb_rotation", 100, .5))
            self.assertEqual([("axis_angle", 5, 100)], [e for e in hand.events if e[0] == "axis_angle"])
            self.assertNotIn(("read",), hand.events[hand.events.index(("axis_angle", 5, 100)) + 1:])

    def test_unconfirmed_axis_speed_prevents_angle_write(self):
        hand = self.index_hand([100] * 6)
        hand.data["speed_settings"][5] = 1000
        hand.write_axis_speed = lambda axis, value: hand.events.append(("axis_speed", axis, value))
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move_axis("bad-speed", "test", "right", "thumb_rotation", 150, .5)
            self.assertEqual("hand_limit_readback_mismatch", result["error"])
            self.assertFalse(result["dispatched"], result)
            self.assertFalse(any(e[0] in ("axis_angle", "angles") for e in hand.events))

    def test_single_axis_move_preserves_unrelated_protected_axis_target(self):
        hand = DFQHand()
        hand.data.update(force_limits=[100] * 6, speed_settings=[100] * 6)
        hand.data["statuses"][3] = 5
        hand.data["angle_targets"][3] = 300
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move_axis("release", "test", "right", "thumb_bend", 150)
            self.assert_sent(result)
            self.assertEqual(300, hand.data["angle_targets"][3])
            self.assertEqual(5, hand.data["statuses"][3])
            self.assertEqual([("axis_angle", 4, 150)], [e for e in hand.events if e[0] == "axis_angle"])
            self.assertEqual([], hand.writes())
            blocked = controller.move_axis("blocked", "test", "right", "index", 150)
            self.assertEqual("hand_protection_active", blocked["error"])
            self.assertFalse(blocked["dispatched"])

    def test_single_axis_hold_resolves_only_receipts_for_that_axis(self):
        hand = DFQHand()
        hand.data.update(force_limits=[100] * 6, speed_settings=[100] * 6)
        hand.data["statuses"][3] = 5
        hand.data["angle_targets"][3] = 300
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            for request, scope in (("thumb", {"finger": "thumb_rotation"}),
                                   ("other", {"finger": "ring"}), ("whole", {})):
                controller._begin(request, request, "right")
                controller._save(request, {"side": "right", "outcome_unknown": True, **scope})
            result = controller.stop_axis("hold", "test", "right", "thumb_rotation")
            self.assertTrue(result["physical_hold_confirmed"], result)
            self.assertFalse(controller.query("thumb")["outcome_unknown"])
            self.assertEqual("hold", controller.query("thumb")["superseded_by_stop"])
            self.assertTrue(controller.query("other")["outcome_unknown"])
            self.assertTrue(controller.query("whole")["outcome_unknown"])
            self.assertEqual(300, hand.data["angle_targets"][3])
            self.assertEqual([("axis_angle", 5, 100)], [e for e in hand.events if e[0] == "axis_angle"])
            blocked = controller.stop_axis("index_hold", "test", "right", "index")
            self.assertEqual("hand_protection_active", blocked["error"])
            self.assertFalse(blocked["dispatched"])

    def test_axis_hold_recognizes_existing_settled_target_without_a_write(self):
        hand = DFQHand()
        hand.data.update(force_limits=[100] * 6, speed_settings=[100] * 6)
        hand.data["statuses"][5] = 2
        hand.data["angle_targets"][5] = 116
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.stop_axis("hold", "test", "right", "thumb_rotation")
            self.assertTrue(result["physical_hold_confirmed"], result)
            self.assertFalse(result["dispatched"])
            self.assertFalse(any(e[0] == "axis_angle" for e in hand.events))
