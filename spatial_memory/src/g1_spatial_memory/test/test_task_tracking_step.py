"""Exercise the world waypoint step through the public marks and MCP contracts."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock

import numpy as np

from test_task_marks import snapshot
from dfq_feedback import AXES
from task_marks import TaskMarks
from task_tool_api import SCENE_SCHEMAS, validate_value


class TrackingStepTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.store = TaskMarks(Path(directory.name) / "marks.json")
        self.scene = snapshot()
        self.body = self.scene["body"]
        self.body.update(feedback_epoch="boot-a", joint_tick=11)
        self.body["links"][0]["xyz"] = [.5, 0, .25]
        self.body["links"].append(dict(name="pelvis", xyz=[.25, .125, 0], quat_xyzw=[0, 0, 0, 1]))
        self.target = dict(name="button", mode="fixed", position_m=[.53, .04, .25])
        self.store.set(dict(marks=[self.target]), self.scene)
        self.args = dict(expected_session="7", names=["button"], frame="body/pelvis",
                         body_time_basis="live_arm_held_shape",
                         contact_point=dict(link="R_hand_base_link", offset_m=[0, 0, 0]),
                         tracking_step=dict(name="button", tolerance_m=.005, max_step_m=.02))

    def step(self, target="button", **options):
        args = dict(self.args, names=[target], tracking_step=dict(self.args["tracking_step"], name=target, **options))
        validate_value(SCENE_SCHEMAS["get_spatial_marks"], args)
        return self.store.get(args, self.scene)["tracking_step"]

    def assert_unavailable(self, step, reason):
        self.assertEqual((step["status"], step["reason"]), ("unavailable", reason))
        self.assertNotIn("translation_m", step)
        self.assertNotIn("sonic_palm_target", step)

    def test_absolute_sonic_target_from_rotated_same_sample_wrist_and_pelvis(self):
        half = 2 ** -.5
        self.body["links"][1]["quat_xyzw"] = [0, 0, half, half]
        self.body["links"].append(dict(name="right_wrist_yaw_link", xyz=[.49, .055, .17],
                                       quat_xyzw=[0, 0, 1, 0]))
        for side, prefix, expected in (("right", "R", [-.095, -.060, .17]),
                                      ("left", "L", [-.045, -.060, .17])):
            self.body["links"][0]["name"] = prefix + "_hand_base_link"
            self.body["links"][2]["name"] = side + "_wrist_yaw_link"
            self.args["contact_point"]["link"] = "body/" + prefix + "_hand_base_link"
            with self.subTest(side=side):
                step = self.step(sonic_side=side)
                palm = step["sonic_palm_target"]
                self.assertEqual(palm["side"], side)
                np.testing.assert_allclose(step["translation_m"], [.016, -.012, 0])
                np.testing.assert_allclose(step["contact_position_m"], [-.125, -.25, .25])
                np.testing.assert_allclose(step["waypoint_position_m"], [-.085, -.28, .25])
                np.testing.assert_allclose(palm["measured_position_m"], expected)
                np.testing.assert_allclose(palm["position_m"], np.add(expected, [.016, -.012, 0]))
                np.testing.assert_allclose(palm["orientation_wxyz"], [half, 0, 0, half])
                self.assertEqual(palm["orientation_wxyz"], palm["measured_orientation_wxyz"])
                self.assertNotIn("sonic_palm_target", self.step())
                within = self.step(sonic_side=side, tolerance_m=.1)
                self.assertEqual(within["status"], "within_tolerance")
                self.assertNotIn("sonic_palm_target", within)
                self.assertNotIn("translation_m", within)
                self.assertEqual(within["contact_position_m"], step["contact_position_m"])
                self.assertEqual(within["waypoint_position_m"], step["waypoint_position_m"])
                self.assertEqual(within["sonic_palm_measurement"], dict(side=side,
                    position_m=palm["measured_position_m"], orientation_wxyz=palm["measured_orientation_wxyz"]))

    def test_sonic_target_requires_side_matched_rigid_contact_and_valid_wrist(self):
        self.assert_unavailable(self.step(sonic_side="right"), "link_unavailable")
        self.assert_unavailable(self.step(sonic_side="left"), "contact_not_on_selected_hand")
        self.body["links"].append(dict(name="right_wrist_yaw_link", xyz=[.4, .1, .2], quat_xyzw=[0,0,0,1]))
        self.args["contact_point"]["link"] = "right_wrist_yaw_link"
        self.assertEqual(self.step(sonic_side="right")["status"], "advance")
        for name in ("right_wrist_roll_link", "left_wrist_yaw_link", "torso_link"):
            self.body["links"].append(dict(name=name, xyz=[0,0,0], quat_xyzw=[0,0,0,1]))
            self.args["contact_point"]["link"] = name
            self.assert_unavailable(self.step(sonic_side="right"), "contact_not_on_selected_hand")
        self.args["contact_point"]["link"] = "R_hand_base_link"
        self.body["links"][2]["quat_xyzw"] = [0,0,0,0]
        self.assert_unavailable(self.step(sonic_side="right"), "invalid rigid transform")

    def test_limit_follows_rotated_pelvis_and_relative_offset(self):
        self.body["links"][1]["quat_xyzw"] = [0, 0, 1, 0]
        step = self.step()
        self.assertEqual((step["status"], step["frame"]), ("advance", "body/pelvis"))
        self.assertAlmostEqual(step["distance_m"], .05)
        np.testing.assert_allclose(step["translation_m"], [-.012, -.016, 0])

        # The last 2.5 cm in map X remains a full 2.5 cm when the caller permits it.
        self.store.set(dict(marks=[dict(name="aim", mode="relative", parent="button", offset_m=[-.005, -.04, 0])]), self.scene)
        step = self.step("aim", max_step_m=.1)
        self.assertEqual(step["status"], "advance")
        np.testing.assert_allclose(step["translation_m"], [-.025, 0, 0], atol=1e-12)

    def test_inclusive_tolerance_does_not_remove_a_margin_from_next_step(self):
        gap = 1 / 32  # Exactly representable, including subtraction of the palm position.
        self.store.set(dict(marks=[dict(self.target, position_m=[.5 + gap, 0, .25])]), self.scene)
        for tolerance in (gap, .05):
            with self.subTest(tolerance=tolerance):
                step = self.step(tolerance_m=tolerance)
                self.assertEqual((step["status"], step["distance_m"]), ("within_tolerance", gap))
                self.assertNotIn("translation_m", step)
        step = self.step(tolerance_m=float(np.nextafter(gap, 0)), max_step_m=.1)
        self.assertEqual(step["status"], "advance")
        self.assertEqual(step["translation_m"], [gap, 0, 0])
        self.body["links"][0]["xyz"][0] += gap
        step = self.step(tolerance_m=0.)
        self.assertEqual((step["status"], step["distance_m"]), ("within_tolerance", 0))
        self.assertNotIn("translation_m", step)

    def test_new_sample_excludes_duplicate_reverse_ambiguous_and_changed_epoch(self):
        previous = self.step()["sample"]
        self.assertEqual(previous, dict(feedback_epoch="boot-a", joint_tick=11))
        for tick in (11, 10, 11 + 2**31):
            with self.subTest(tick=tick):
                self.body["joint_tick"] = tick
                self.assert_unavailable(self.step(after_sample=previous), "new_arm_sample_required")
        self.body["joint_tick"] = 12
        self.assertEqual(self.step(after_sample=previous)["status"], "advance")
        self.body["joint_tick"] = 0
        self.assertEqual(self.step(after_sample=dict(previous, joint_tick=2**32-1))["status"], "advance")
        self.body["feedback_epoch"] = "boot-b"
        self.assert_unavailable(self.step(after_sample=previous), "feedback_epoch_changed")

    def test_unusable_feedback_and_map_never_offer_translation(self):
        for scene_change, body_change, reason in [
                ({}, dict(joint_age_ms=351), "stale_joint_sample"),
                ({}, dict(held=True, display_allowed=True), "body_unavailable"),
                ({}, dict(joint_tick=None), "arm_sample_unavailable"),
                ({}, dict(joint_tick=2**32), "arm_sample_unavailable"),
                ({}, dict(feedback_epoch=""), "arm_sample_unavailable"),
                (dict(fresh=False), {}, "stale_map_pose"),
                (dict(frame=None), {}, "stale_map_pose"),
                (dict(session="8"), {}, "map_session_changed"),
                (dict(session=None), {}, "map_session_unavailable")]:
            with self.subTest(scene=scene_change, body=body_change):
                scene = dict(self.scene, **scene_change)
                scene["body"] = dict(self.body, **body_change)
                self.assert_unavailable(self.store.get(self.args, scene)["tracking_step"], reason)

    def test_remembered_surface_can_advance_until_its_parent_reports_conflict(self):
        self.store.set(dict(marks=[dict(self.target, mode="surface"),
                                   dict(name="aim", mode="relative", parent="button", offset_m=[-.01, 0, 0])]), self.scene)
        result = self.store.get(self.args, self.scene)
        self.assertEqual(result["marks"][0]["map_state"], "remembered")
        self.assertEqual(result["tracking_step"]["status"], "advance")
        model = Mock()
        model.constraint.return_value = dict(status="conflict", session="7", version=1)
        self.store.refine(model)
        for name in ("button", "aim"):
            self.assert_unavailable(self.step(name), "needs_view")

    def test_attached_rigid_and_their_descendants_are_not_static_waypoints(self):
        self.store.set(dict(marks=[
            dict(self.target, name="grip", mode="attached", attachment_confirmed=True, parent_frame="body/R_hand_base_link"),
            dict(self.target, name="piece", mode="rigid", group="tray"),
            dict(name="grip-tip", mode="relative", parent="grip"),
            dict(name="piece-tip", mode="relative", parent="piece"),
        ]), self.scene)
        for name in ("grip", "piece", "grip-tip", "piece-tip"):
            with self.subTest(name=name):
                self.assert_unavailable(self.step(name), "static_waypoint_required")

    def test_request_requires_pinned_session_pelvis_basis_contact_and_valid_limits(self):
        for key, reason in [("expected_session", "expected_session_required"), ("frame", "live_pelvis_frame_required"),
                            ("body_time_basis", "live_pelvis_frame_required"), ("contact_point", "live_contact_point_required")]:
            with self.subTest(key=key):
                args = self.args.copy()
                args.pop(key)
                self.assert_unavailable(self.store.get(args, self.scene)["tracking_step"], reason)
        args = dict(self.args, names=["absent"])
        self.assert_unavailable(self.store.get(args, self.scene)["tracking_step"], "waypoint_unavailable")
        for option in (dict(max_step_m=0), dict(max_step_m=-1), dict(max_step_m=float("inf")),
                       dict(tolerance_m=-.01), dict(tolerance_m=True),
                       dict(after_sample=dict(feedback_epoch="boot-a", joint_tick=2**32))):
            with self.subTest(option=option), self.assertRaises(ValueError):
                self.step(**option)
        for key in ("name", "max_step_m", "tolerance_m"):
            args = copy.deepcopy(self.args)
            args["tracking_step"].pop(key)
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate_value(SCENE_SCHEMAS["get_spatial_marks"], args)
        args = self.args.copy()
        args.pop("tracking_step")
        self.assertNotIn("tracking_step", self.store.get(args, self.scene))

    def test_hand_sample_floor_requires_a_finger_and_a_uint64_decimal_string(self):
        for floor in ("1", str(2**64 - 1)):
            with self.subTest(floor=floor):
                step = self.step(min_hand_sample_ns=floor)
                self.assert_unavailable(step, "hand_sample_unavailable")
                self.assertNotIn("hand_sample_ns", step)
        for invalid in (None, True, 10, "", "0", "01", "-1", "+1", "12.2", "１", "1\n", str(2**64)):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "min_hand_sample_ns"):
                self.step(min_hand_sample_ns=invalid)

    def test_current_wrist_with_held_measured_finger_shape_continues_tracking(self):
        config = Path(__file__).resolve().parents[1] / "config/g1_dfq_fingers.json"
        self.body["sources"] = dict(urdf_sha256=json.loads(config.read_text())["source_sha256"])
        self.body["hands"] = dict(right=dict(geometry_available=True, held=True, fresh=False, source="dfq_fc03_1546",
                                             axis_order=list(AXES), positions_raw=[1000]*6, sample_ns="300000000",
                                             age_ms=700, read_span_ms=8))
        self.body["links"].append(dict(name="R_index_intermediate", hand_side="right",
                                       xyz=[9, 9, 9], quat_xyzw=[0, 0, 0, 1]))
        self.args["contact_point"] = dict(link="R_index_intermediate", site="model_tip")
        self.body["links"].append(dict(name="right_wrist_yaw_link", xyz=[.42,-.01,.25], quat_xyzw=[0,0,0,1]))
        self.args["tracking_step"]["sonic_side"] = "right"
        result = self.store.get(self.args, self.scene)
        observation = result["contact_point"]["observation"]
        self.assertTrue(observation["arm_fresh"] and observation["hand_shape_held"])
        before = result["tracking_step"]
        self.assertEqual(before["status"], "advance")
        self.assertEqual(before["hand_sample_ns"], "300000000")
        np.testing.assert_allclose(before["sonic_palm_target"]["measured_position_m"], [.35, -.11, .25])
        self.body["joint_tick"] += 1
        self.body["links"][0]["xyz"][0] += .02
        step = self.step(after_sample=before["sample"])
        self.assertEqual(step["status"], "advance")
        self.assertNotAlmostEqual(step["distance_m"], before["distance_m"])
        for tolerance, outcome in ((0., "advance"), (1., "within_tolerance")):
            with self.subTest(outcome=outcome):
                hand = self.body["hands"]["right"]
                hand.update(sample_ns="300000000", positions_raw=[1000]*6)
                self.body["joint_tick"] += 1
                rejected = self.step(min_hand_sample_ns="400000000", tolerance_m=tolerance)
                self.assert_unavailable(rejected, "new_hand_sample_required")
                self.assertEqual(rejected["hand_sample_ns"], "300000000")
                self.assertNotIn("sonic_palm_measurement", rejected)
                self.assertNotIn("sonic_palm_target", rejected)
                hand.update(sample_ns="400000000", positions_raw=[700]*6, age_ms=600)
                for floor in ("399999999", "400000000"):
                    accepted = self.step(min_hand_sample_ns=floor, tolerance_m=tolerance)
                    self.assertEqual((accepted["status"], accepted["hand_sample_ns"]), (outcome, "400000000"))


if __name__ == "__main__":
    unittest.main()
