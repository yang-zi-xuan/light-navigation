"""DFQ feedback tests for mixed statuses and acknowledgment without movement."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import tempfile
import threading
import unittest

from agent_harness.inspire_dfq_control import InspireDFQController
from agent_harness.inspire_hand_protocol import InspireHandError
from test_inspire_hand_control import FakeHand


class DFQHand(FakeHand):
    def __init__(self, follows=True):
        super().__init__(follows=follows)
        self.data.update(positions=[100] * 6, angle_targets=[100] * 6,
                         statuses=[255] * 6, current_ma=[0] * 6)
        self.angle_callback = lambda hand: hand.data.update(statuses=[255, 2, 255, 255, 255, 255])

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

    def test_single_axis_force_applies_only_to_the_addressed_finger_before_motion(self):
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
                    self.assertTrue(result["reached"], result)
                    expected = [100] * 6
                    expected[axis] = 500
                    self.assertEqual(expected, hand.data["force_limits"])
                    self.assertEqual([("axis_force", axis, 500)],
                                     [event for event in hand.events if event[0] in ("forces", "axis_force")])
                    force_write = hand.events.index(("axis_force", axis, 500))
                    angle_write = hand.events.index(("axis_angle", axis, 900))
                    self.assertIn(("read_forces",), hand.events[force_write + 1:angle_write])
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
                    self.assertTrue(moved["reached"], moved)
                    writes = [event for event in hand.events if event[0] in ("forces", "axis_force", "angles")]
                    self.assertEqual([("forces", [500] * 6), ("angles", [900] * 6)], writes)
                    self.assertEqual([500] * 6, hand.data["force_limits"])
                    self.assertEqual([100] * 6, hand.data["speed_settings"])
                    if side == "left":
                        self.assertEqual([100] * 6, right.data["force_limits"])
                    hand.events.clear()
                    moved = controller.move(side + "-again", "test", side, [850] * 6, .5)
                    self.assertTrue(moved["reached"], moved)
                    self.assertFalse(any(e[0] in ("forces", "axis_force") for e in hand.events))

    def test_wrong_force_readback_prevents_angle_writes(self):
        class HandIgnoringForceWrite(DFQHand):
            def write_axis_force(self, axis, value):
                self.events.append(("axis_force", axis, value))

        hand = HandIgnoringForceWrite()
        hand.data.update(force_limits=[100] * 6, speed_settings=[100] * 6)
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, right=hand) as controller:
            result = controller.move_axis("bad-force", "test", "right", "ring", 50, .5)
            self.assertFalse(result["ok"], result)
            self.assertIn(("axis_force", 1, 500), hand.events)
            self.assertFalse(any(event[0] in ("axis_angle", "angles") for event in hand.events))

    def test_whole_hand_checks_all_retained_targets_before_raising_any_force(self):
        hand = self.index_hand([1000] * 6)
        hand.data["angle_targets"][4] = 650
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, left=hand) as controller:
            blocked = controller.move("curl", "test", "left", [900] * 6, .5)
            self.assertFalse(blocked["ok"], blocked)
            self.assertEqual("stop_before_force_increase", blocked["error"])
            self.assertEqual([100] * 6, hand.data["force_limits"])
            self.assertFalse(any(e[0] in ("forces", "axis_force", "angles", "axis_angle") for e in hand.events))
            stopped = controller.stop_axis("cancel-old", "test", "left", "thumb_bend")
            self.assertTrue(stopped["physical_hold_confirmed"], stopped)
            self.assertEqual(1000, hand.data["angle_targets"][4])
            self.assertEqual([100] * 6, hand.data["force_limits"])
            moved = controller.move("new-curl", "test", "left", [900] * 6, .5)
            self.assertTrue(moved["reached"], moved)
            self.assertEqual([500] * 6, hand.data["force_limits"])

    def test_stop_neutralizes_settled_thumb_offset_before_force_increase(self):
        hand = self.index_hand([298, 298, 296, 1000, 987, 686])
        hand.data["angle_targets"][5] = 701
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, left=hand) as controller:
            held = controller.stop_axis("stop-thumb", "test", "left", "thumb_rotation")
            self.assertTrue(held["physical_hold_confirmed"], held)
            self.assertEqual(686, hand.data["angle_targets"][5])
            self.assertEqual([100] * 6, hand.data["force_limits"])
            moved = controller.move_axis("change-thumb", "test", "left", "thumb_rotation", 686, .5)
            self.assertTrue(moved["reached"], moved)
            writes = [e for e in hand.events if e[0] in ("axis_angle", "axis_force", "forces")]
            self.assertEqual([("axis_angle", 5, 686), ("axis_force", 5, 500), ("axis_angle", 5, 686)], writes)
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
            self.assertTrue(result["reached"], result)
            self.assertGreater(len(result["completed_steps"]), 1)
            self.assertFalse(hand.writes("forces"))
            writes = [e for e in hand.events if e[0] in ("axis_force", "axis_angle")]
            limits = [100] * 6
            for index, (operation, axis, value) in enumerate(writes):
                if operation == "axis_force":
                    self.assertEqual(500, value)
                    self.assertEqual(("axis_angle", axis), writes[index + 1][:2])
                    limits[axis] = value
                else:
                    self.assertEqual(500, limits[axis])
            self.assertEqual(limits, hand.data["force_limits"])

    def test_index_opens_after_confirming_thumb_clearance(self):
        hand = self.index_hand([5, 0, 0, 225, 339, 222])
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            request = ("open", "test", "right", "index", 260, .5)
            result = controller.move_axis(*request)
            self.assertTrue(result["reached"], result)
            self.assertIn(result["completed_steps"][0]["finger"], ("thumb_bend", "thumb_rotation"))
            self.assertEqual("index", result["completed_steps"][-1]["finger"])
            self.assertEqual(260, hand.data["positions"][3])
            self.assertEqual(result, controller.move_axis(*request))
            writes = [event for event in hand.events if event[0] == "axis_angle"]
            self.assertEqual(len(result["planned_steps"]), len(writes))
            self.assertEqual(("axis_angle", 3, 260), writes[-1])
            self.assertFalse(hand.writes())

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
            self.assertTrue(result["reached"], result)

    def test_pinky_command_supersedes_an_index_plan_during_thumb_clearance(self):
        hand = self.index_hand([5, 0, 0, 225, 339, 222], follows=False)
        request = ("open", "test", "right", "index", 260, 3.0)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            with ThreadPoolExecutor(max_workers=1) as pool:
                pending = pool.submit(controller.move_axis, *request)
                self.assertTrue(hand.angle_written.wait(2))
                hand.follows = True
                replacement = controller.move_axis("curl", "test", "right", "pinky", 100, .5)
                self.assertTrue(replacement["reached"], replacement)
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
            self.assertTrue(result["reached"], result)
            self.assertEqual([("axis_angle", 3, 1000)], [e for e in hand.events if e[0] == "axis_angle"])

    def test_index_rejects_blocked_path_without_writes(self):
        hand = self.index_hand([5, 0, 0, 225, 339, 222])
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move_axis("close", "test", "right", "index", 220, .5)
            self.assertEqual("index_path_blocked", result["error"])
            self.assertFalse(result["dispatched"])
            self.assertFalse(any(e[0] == "axis_angle" for e in hand.events))

    def test_motion_with_partial_status_reports_is_verified_from_positions(self):
        hand = DFQHand()
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = self.move(controller)
            self.assertTrue(result["reached"], result)
            self.assertEqual(150, result["positions"][1])
            self.assertEqual(1, len(hand.writes("angles")))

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
            self.assertTrue(accepted["reached"], accepted)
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
            self.assertTrue(result["reached"], result)
            self.assertEqual([("angles", targets)], hand.writes("angles"))

    def test_whole_hand_timeout_writes_no_hold_and_accepts_a_new_axis_command(self):
        class HandWithSettlingThumb(DFQHand):
            def write_axis_angle(self, axis, angle):
                super().write_axis_angle(axis, angle)
                self.data["positions"][5] = 701

        hand = HandWithSettlingThumb(follows=False)
        hand.data["positions"][5] = hand.data["angle_targets"][5] = 686
        target = [100, 150, 100, 100, 100, 701]
        request = ("attempt", "test", "right", target, .5)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move(*request)
            self.assertFalse(result["reached"])
            self.assertTrue(result["dispatched"])
            self.assertEqual("expired", result["status"])
            self.assertEqual("target_not_reached", result["error"])
            self.assertFalse(result["outcome_unknown"])
            self.assertEqual(result, controller.move(*request))
            self.assertEqual(result, controller.query("attempt"))
            self.assertEqual([("angles", target)], hand.writes("angles"))
            hand.follows = True
            result = controller.move_axis("curl", "test", "right", "pinky", 60, .5)
            self.assertTrue(result["reached"], result)
            self.assertEqual(701, result["positions"][5])
            self.assertEqual([60, 150, 100, 100, 100, 701], hand.data["angle_targets"])
            stopped = controller.stop("stop", "test", "right")
            self.assertTrue(stopped["physical_hold_confirmed"], stopped)
            self.assertEqual([60, 100, 100, 100, 100, 701], hand.data["angle_targets"])

    def test_single_axis_timeout_leaves_the_target_until_a_replacement(self):
        hand = self.index_hand([100] * 6, follows=False)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move_axis("first", "test", "right", "pinky", 50, .5)
            self.assertEqual("expired", result["status"])
            self.assertFalse(result["reached"])
            self.assertFalse(result["outcome_unknown"])
            hand.follows = True
            result = controller.move_axis("next", "test", "right", "pinky", 80, .5)
            self.assertTrue(result["reached"], result)
            self.assertEqual([("axis_angle", 0, 50), ("axis_angle", 0, 80)],
                             [event for event in hand.events if event[0] == "axis_angle"])

    def test_new_axis_command_supersedes_an_inflight_move_but_replaying_its_id_does_not(self):
        hand = self.index_hand([100] * 6, follows=False)
        sent = threading.Event()
        hand.angle_callback = lambda _: sent.set()
        target = [90] * 6
        request = ("first", "test", "right", target, 3.0)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            with ThreadPoolExecutor(max_workers=1) as pool:
                pending = pool.submit(controller.move, *request)
                self.assertTrue(sent.wait(2))
                self.assertEqual("executing", controller.move(*request)["status"])
                conflict = controller.move("first", "test", "right", [89] * 6, 3.0)
                self.assertEqual("request_id_conflict", conflict["error"])
                self.assertFalse(pending.done())
                hand.follows = True
                new = controller.move_axis("next", "test", "right", "pinky", 60, .5)
                self.assertTrue(new.get("reached"), new)
                first = pending.result(timeout=2)
            self.assertEqual("superseded", first["status"])
            self.assertFalse(first["reached"])
            self.assertEqual(first, controller.move(*request))
            self.assertEqual([("angles", target)], hand.writes("angles"))
            self.assertEqual([("axis_angle", 0, 60)],
                             [event for event in hand.events if event[0] == "axis_angle"])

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
                self.assertFalse(pending.result(timeout=2)["reached"])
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
                controller._save("legacy", {
                    "ok": False, "accepted": True, "side": "right", "dispatched": True,
                    "status": "outcome_unknown", "outcome_unknown": True, "reached": False,
                    "error": "target_not_reached", "start_positions": [1000] * 6, "target": args["angles"],
                    "positions": list(hand.data["positions"]), "hold_confirmed": False})
            with self.controller(hand, directory) as restarted:
                result = restarted.move_axis("curl", "test", "right", "pinky", 300, .5)
                self.assertTrue(result.get("reached"), result)
                self.assertEqual(701, hand.data["angle_targets"][5])
                self.assertFalse(restarted.move(**args)["reached"])
                self.assertEqual([], hand.writes("angles"))
                self.assertEqual([("axis_angle", 0, 300)],
                                 [event for event in hand.events if event[0] == "axis_angle"])

    def test_lost_write_ack_is_still_unknown_and_prevents_an_automatic_retry(self):
        hand = DFQHand()
        hand.angle_error = InspireHandError("serial_timeout", dispatched=True, outcome_unknown=True)
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = self.move(controller)
            self.assertTrue(result["outcome_unknown"])
            hand.angle_error = None
            self.assertEqual(result, self.move(controller))
            blocked = controller.move_axis("curl", "test", "right", "pinky", 60, .5)
            self.assertEqual("unresolved_hand_motion", blocked["error"])
            self.assertFalse(blocked["dispatched"])
            self.assertEqual(1, len(hand.writes("angles")))
            self.assertFalse(any(event[0] == "axis_angle" for event in hand.events))

    def test_reconcile_acknowledged_thumb_holds_before_independent_axis_motion(self):
        hand = self.index_hand([891, 917, 920, 930, 796, 618])
        hand.data.update(angle_targets=[891, 917, 920, 930, 796, 638], statuses=[255] * 6,
                         speed_settings=[1000] * 6, force_limits=[500] * 5 + [259])
        with tempfile.TemporaryDirectory() as directory, self.configured_controller(directory, left=hand) as controller:
            for rid, target, observed in (("z-first", 672, 657), ("a-last", 638, 623)):
                controller._begin(rid, rid, "left")
                controller._save(rid, dict(ok=False, accepted=True, side="left", finger="thumb_rotation",
                    status="outcome_unknown", dispatched=True, outcome_unknown=True, physical_hold_confirmed=False,
                    error="target_not_reached", hold_target=target, positions=[891, 917, 920, 930, 796, observed]))
            state = controller.state("left")["hands"]["left"]
            self.assertEqual(["z-first", "a-last"], state["unresolved_request_ids"])
            self.assertEqual(100, state["configured_speed_limit"])
            hand.data["angle_targets"][5] = 672  # Older matching receipt is insufficient.
            self.assertEqual("unresolved_hand_motion", controller.move_axis("old", "test", "left", "pinky", 150)["error"])
            hand.data["angle_targets"][5] = 638
            hand.data["current_ma"][5] = 3
            self.assertEqual("unresolved_hand_motion", controller.move_axis("busy", "test", "left", "pinky", 150)["error"])
            hand.data["current_ma"][5] = 0
            moved = controller.move_axis("curl", "test", "left", "pinky", 150)
            self.assertTrue(moved["reached"], moved)
            self.assertEqual(moved, controller.move_axis("curl", "test", "left", "pinky", 150))
            self.assertEqual([], controller.state("left")["hands"]["left"]["unresolved_request_ids"])
            self.assertEqual([100, 1000, 1000, 1000, 1000, 1000], hand.data["speed_settings"])
            self.assertEqual(638, hand.data["angle_targets"][5])
            self.assertEqual(259, hand.data["force_limits"][5])
            self.assertEqual([("axis_speed", 0, 100), ("axis_angle", 0, 150)],
                             [e for e in hand.events if e[0].startswith("axis_")])
            for rid in ("z-first", "a-last"):
                old = controller.query(rid)
                self.assertEqual("expired", old["status"])
                self.assertFalse(old["physical_hold_confirmed"])
                self.assertFalse(old["ok"])
            denied = controller.move_axis("force", "test", "left", "thumb_rotation", 460)
            self.assertEqual("stop_before_force_increase", denied["error"])
            self.assertEqual(259, hand.data["force_limits"][5])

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

    def test_ff_thumb_status_requires_position_current_and_stability(self):
        hand = self.index_hand([100] * 6)
        def move_without_report(axis, value):
            hand.data["angle_targets"][axis] = value
            hand.data["positions"][axis] = value
            hand.data["statuses"][axis] = 255
        hand.write_axis_angle = move_without_report
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            hand.data["current_ma"][5] = 9
            self.assertFalse(controller.move_axis("busy", "test", "right", "thumb_rotation", 125, .5)["reached"])
            hand.data["current_ma"][5] = 0
            accepted = controller.move_axis("still", "test", "right", "thumb_rotation", 100, .5)
            self.assertTrue(accepted["reached"], accepted)

    def test_unconfirmed_axis_speed_prevents_angle_write(self):
        hand = self.index_hand([100] * 6)
        hand.data["speed_settings"][5] = 1000
        hand.write_axis_speed = lambda axis, value: hand.events.append(("axis_speed", axis, value))
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move_axis("bad-speed", "test", "right", "thumb_rotation", 150, .5)
            self.assertEqual("hand_limit_readback_mismatch", result["error"])
            self.assertFalse(any(e[0] in ("axis_angle", "angles") for e in hand.events))

    def test_single_axis_move_preserves_unrelated_protected_axis_target(self):
        hand = DFQHand()
        hand.data.update(force_limits=[100] * 6, speed_settings=[100] * 6)
        hand.data["statuses"][3] = 5
        hand.data["angle_targets"][3] = 300
        with tempfile.TemporaryDirectory() as directory, self.controller(hand, directory) as controller:
            result = controller.move_axis("release", "test", "right", "thumb_bend", 150)
            self.assertTrue(result["reached"], result)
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
