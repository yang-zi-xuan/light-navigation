"""Task coordinates, live scan refinement and binary observation regressions."""
import copy
import inspect
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from task_marks import TaskMarks
from dfq_feedback import AXES
from task_tool_api import SCENE_SCHEMAS, validate_value
from scene_data import BodyCache
from task_observations import ObservationQueue, ObservationStream, cloud_xyz


def snapshot(stamp=1_000_000_000, session="7"):
    return dict(status="ok", fresh=True, session=session, frame="map", pose_ns=str(stamp),
                base=dict(position=[.2, 0, 0], orientation=[0, 0, 0, 1]),
                body=dict(status="ok", fresh=True, overlay_allowed=True, frame="map", session=session,
                          pose_ns=str(stamp), joint_ns=str(stamp), joint_age_ms=5, receipt_age_s=.01,
                          links=[dict(name="R_hand_base_link", xyz=[.7, -.1, .4], quat_xyzw=[0, 0, 0, 1])]))


def plane(seed=0, x=1., tilt=0., noise=.003, extent=.065):
    rng = np.random.default_rng(seed)
    yz = rng.uniform(-extent, extent, (600, 2))
    return np.column_stack((x + tilt * yz[:, 0] + rng.normal(0, noise, len(yz)), yz))


class MarkTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.path = Path(self.directory.name) / "marks.json"
        self.store = TaskMarks(self.path)
        self.snap = snapshot()

    def tearDown(self):
        self.directory.cleanup()

    def set_marks(self, marks, **extra):
        return self.store.set(dict(marks=marks, **extra), self.snap)

    def test_live_arm_recomputes_finger_from_palm_and_independently_aged_shape(self):
        self.set_marks([dict(name="button", position_m=[1, .3, .4], normal=[-1, 0, 0])])
        stamp = 100_000_000_000_000
        scene = snapshot(stamp)
        body = scene["body"]
        checksum = json.loads((Path(__file__).resolve().parents[1]/"config/g1_dfq_fingers.json").read_text())["source_sha256"]
        body.update(feedback_epoch="e", joint_tick=12, sources=dict(urdf_sha256=checksum))
        hand = dict(geometry_available=True, held=True, fresh=False, source="dfq_fc03_1546",
                    axis_order=list(AXES), positions_raw=[1000]*6, sample_ns=str(stamp - 2_000_000_000),
                    age_ms=2000, read_span_ms=10)
        body["hands"] = {"right": hand}
        palm = body["links"][0]
        body["links"].append(dict(name="R_index_intermediate", hand_side="right",
                                  xyz=[9, 9, 9], quat_xyzw=[0, 0, 0, 1]))
        args = dict(names=["button"], body_time_basis="live_arm_held_shape",
                    contact_point=dict(link="R_index_intermediate", offset_m=[.01, .002, -.003]))
        validate_value(SCENE_SCHEMAS["get_spatial_marks"], args)
        first = self.store.get(args, scene)["contact_point"]
        obs = first["observation"]
        self.assertTrue(obs["arm_fresh"] and obs["hand_shape_held"] and first["held"])
        self.assertFalse(first["fresh"])
        self.assertEqual((obs["joint_tick"], obs["hand_age_ms"], obs["hand_sample_ns"]), (12, 2000, hand["sample_ns"]))
        relative = np.array(first["position_m"]) - palm["xyz"]
        self.assertLess(np.linalg.norm(relative), .3)  # Disregard the deliberately incorrect old map finger XYZ.
        palm.update(xyz=[.8, -.2, .45], quat_xyzw=[0, 0, np.sqrt(.5), np.sqrt(.5)])
        body["joint_tick"] += 1
        result = self.store.get(args, scene)
        point = result["contact_point"]
        self.assertEqual(point["observation"]["joint_tick"], 13)
        expected = np.array(palm["xyz"]) + [-relative[1], relative[0], relative[2]]
        np.testing.assert_allclose(point["position_m"], expected, atol=1e-7)
        error = result["marks"][0]["from_contact"]
        delta = np.array([1, .3, .4]) - expected
        np.testing.assert_allclose(error["delta_m"], delta, atol=1e-7)
        np.testing.assert_allclose(error["tangent_delta_m"], [0, delta[1], delta[2]], atol=1e-7)
        self.assertAlmostEqual(error["normal_component_m"], -delta[0])
        original = list(hand["positions_raw"])
        hand["positions_raw"][3] = 0
        bent = self.store.get(args, scene)["contact_point"]
        self.assertGreater(np.linalg.norm(np.array(bent["position_m"]) - expected), .005)
        hand["positions_raw"] = original
        hand.update(sample_ns=str(stamp), age_ms=10, held=False, fresh=True)
        self.assertFalse(self.store.get(args, scene)["contact_point"]["observation"]["hand_shape_held"])

        for body_changes, hand_changes in [
                (dict(joint_age_ms=351), {}), (dict(session="8"), {}), (dict(held=True), {}),
                ({}, dict(age_ms=86_400_001)), ({}, dict(sample_ns=str(stamp-86_400_000_000_001))),
                ({}, dict(sample_ns=str(stamp+5_000_000_000))), ({}, dict(source="command")),
                ({}, dict(positions_raw=[1]*5)), (dict(sources=dict(urdf_sha256="wrong-model")), {})]:
            invalid = copy.deepcopy(scene)
            invalid["body"].update(body_changes)
            invalid["body"]["hands"]["right"].update(hand_changes)
            with self.subTest(body=body_changes, hand=hand_changes):
                result = self.store.get(args, invalid)
                self.assertIsNone(result["contact_point"]["position_m"])
                self.assertNotIn("from_contact", result["marks"][0])

    def test_contact_point_offsets_and_deltas_in_pelvis_frame(self):
        self.set_marks([dict(name="target", position_m=[1, .2, .4], normal=[-1, 0, 0])])
        q = [0, 0, np.sqrt(.5), np.sqrt(.5)]
        links = self.snap["body"]["links"]
        self.snap["body"].update(feedback_epoch="boot-2", joint_tick=0)
        links[0]["quat_xyzw"] = q
        links.append(dict(name="pelvis", xyz=[.1, .1, 0], quat_xyzw=q))
        args = dict(names=["target"], frame="body/pelvis",
                    contact_point=dict(link="R_hand_base_link", offset_m=[.1, 0, 0]))
        before = self.path.read_bytes()
        validate_value(SCENE_SCHEMAS["get_spatial_marks"], args)
        result = self.store.get(args, self.snap)
        contact, mark = result["contact_point"], result["marks"][0]
        np.testing.assert_allclose(contact["position_m"], [-.1, -.6, .4], atol=1e-10)
        np.testing.assert_allclose(contact["link_pose"]["xyz"], [-.2, -.6, .4], atol=1e-10)
        np.testing.assert_allclose(contact["link_pose"]["quat_xyzw"], [0, 0, 0, 1], atol=1e-10)
        np.testing.assert_allclose(mark["from_contact"]["delta_m"], [.2, -.3, 0], atol=1e-10)
        self.assertAlmostEqual(mark["from_contact"]["distance_m"], np.hypot(.2, .3))
        self.assertAlmostEqual(mark["from_contact"]["normal_component_m"], -.3)
        self.assertAlmostEqual(mark["from_contact"]["tangent_distance_m"], .2)
        self.assertEqual(mark["quality"], "coarse")
        self.assertEqual(mark["from_contact"]["target_quality"], mark["quality"])
        self.assertEqual(mark["from_contact"]["target_state"], mark["state"])
        self.assertEqual(contact["status"], "observed")
        self.assertEqual(contact["observation"]["joint_ns"], self.snap["pose_ns"])
        self.assertEqual(contact["observation"]["feedback_epoch"], "boot-2")
        self.assertEqual(contact["observation"]["joint_tick"], 0)
        self.assertFalse(mark["from_contact"]["held"])
        self.assertEqual(mark["from_contact"]["point_basis"], "link_offset")
        self.assertEqual(self.path.read_bytes(), before)

    def test_index_tip_uses_verified_mesh_site_and_decomposes_panel_error(self):
        self.set_marks([dict(name="panel", mode="fixed", position_m=[.75, -.14, .39],
                             normal=[-.8, -.6, 0])])
        package = Path(__file__).resolve().parents[1]
        model = json.loads((package/"config/g1_dfq_fingers.json").read_text())
        body = self.snap["body"]
        body["sources"] = dict(urdf_sha256=model["source_sha256"])
        q = [0, 0, np.sqrt(.5), np.sqrt(.5)]
        for side, link in [("left", "L_index_intermediate"), ("right", "R_index_intermediate")]:
            with self.subTest(side=side):
                body["hands"] = {side: dict(sample_ns=self.snap["pose_ns"], age_ms=10., read_span_ms=2.,
                                            geometry_available=True, fresh=True)}
                body["links"] = [dict(name=link, xyz=[.7, -.1, .4], quat_xyzw=q, hand_side=side)]
                args = dict(names=["panel"], contact_point=dict(link=link, site="model_tip"))
                validate_value(SCENE_SCHEMAS["get_spatial_marks"], args)
                result = self.store.get(args, self.snap)
                offset = model["model_tip_m"][link]
                tip = np.array([.7-offset[1], -.1+offset[0], .4+offset[2]])
                np.testing.assert_allclose(result["contact_point"]["position_m"], tip, atol=1e-8)
                delta = np.array([.75, -.14, .39]) - tip
                error = result["marks"][0]["from_contact"]
                np.testing.assert_allclose(error["delta_m"], delta)
                normal = np.array([-.8, -.6, 0])
                np.testing.assert_allclose(error["normal_delta_m"], normal * (delta @ normal))
                np.testing.assert_allclose(np.add(error["normal_delta_m"], error["tangent_delta_m"]), delta)
                self.assertAlmostEqual(np.dot(error["tangent_delta_m"], normal), 0.)
                self.assertEqual((error["point_basis"], error["target_mode"], error["target_quality"]),
                                 ("model_fingertip", "fixed", "coarse"))
                origin = self.store.get(dict(args, contact_point=dict(link=link, offset_m=[0,0,0])), self.snap)
                self.assertEqual(origin["marks"][0]["from_contact"]["point_basis"], "link_origin")
                self.assertAlmostEqual(np.linalg.norm(np.subtract(origin["contact_point"]["position_m"], tip)),
                                       .04553, delta=.00005)
        body["sources"]["urdf_sha256"] = "different"
        result = self.store.get(args, self.snap)
        self.assertEqual(result["contact_point"]["reason"], "finger_model_unavailable_or_mismatched")
        self.assertNotIn("from_contact", result["marks"][0])
        for spec in [dict(link=link, site="model_tip", offset_m=[0,0,0]), dict(link=link),
                     dict(link="L_index_proximal", site="model_tip")]:
            with self.assertRaises(ValueError):
                validate_value(SCENE_SCHEMAS["get_spatial_marks"], dict(args, contact_point=spec))

    def test_world_residual_survives_pelvis_motion_and_uses_reselected_target(self):
        target = dict(name="button", mode="fixed", position_m=[1., .12, .4])
        self.set_marks([target])
        args = dict(names=["button"], expected_session="7", frame="body/pelvis",
                    body_time_basis="live_arm_held_shape",
                    contact_point=dict(link="R_hand_base_link", offset_m=[.04, 0, 0]))
        validate_value(SCENE_SCHEMAS["get_spatial_marks"], args)
        self.snap["body"]["links"].append(dict(name="pelvis", xyz=[0, 0, 0], quat_xyzw=[0, 0, 0, 1]))
        self.snap["body"]["joint_tick"] = 3
        first = self.store.get(args, self.snap)
        self.assertEqual(first["map_frame"], "map")
        np.testing.assert_allclose(first["contact_point"]["map_position_m"], [.74, -.1, .4])
        np.testing.assert_allclose(first["marks"][0]["from_contact"]["map_delta_m"], [.26, .22, 0])

        scene = copy.deepcopy(self.snap)
        body = scene["body"]
        scene["pose_ns"] = body["pose_ns"] = body["joint_ns"] = "1150000000"
        body["joint_tick"] = 4
        yaw90 = [0, 0, np.sqrt(.5), np.sqrt(.5)]
        body["links"][0].update(xyz=[.8, .01, .4], quat_xyzw=yaw90)
        body["links"][1].update(xyz=[.1, .02, 0], quat_xyzw=yaw90)
        turned = self.store.get(args, scene)
        point, mark = turned["contact_point"], turned["marks"][0]
        self.assertTrue(point["observation"]["arm_fresh"])
        self.assertEqual(point["observation"]["joint_tick"], 4)
        self.assertEqual((mark["map_state"], mark["map_quality"]), ("usable", "coarse"))
        np.testing.assert_allclose(point["map_position_m"], [.8, .05, .4])
        np.testing.assert_allclose(mark["map_position_m"], target["position_m"])
        np.testing.assert_allclose(mark["from_contact"]["map_delta_m"], [.2, .07, 0])
        np.testing.assert_allclose(mark["from_contact"]["delta_m"], [.07, -.2, 0])

        revised = dict(target, position_m=[1.03, .13, .4])
        self.store.set(dict(session="7", marks=[revised]), scene)
        mark = self.store.get(args, scene)["marks"][0]
        np.testing.assert_allclose(mark["from_contact"]["map_delta_m"], [.23, .08, 0])
        np.testing.assert_allclose(mark["from_contact"]["delta_m"], [.08, -.23, 0])
        body["joint_age_ms"] = 401
        stale = self.store.get(args, scene)
        mark = stale["marks"][0]
        self.assertEqual(stale["contact_point"]["reason"], "stale_joint_sample")
        self.assertEqual((mark["map_state"], mark["map_position_m"]), ("usable", revised["position_m"]))
        self.assertIsNone(mark["position_m"])
        self.assertNotIn("from_contact", mark)

    def test_pinned_query_rejects_same_named_target_in_new_map(self):
        target = dict(name="button", mode="fixed", position_m=[1., 0, .4])
        self.set_marks([target])
        args = dict(expected_session="7", names=["button"], pairs=[["button", "button"]],
                    contact_point=dict(link="R_hand_base_link", offset_m=[0, 0, 0]))
        changed = snapshot(session="8")
        self.store.set(dict(session="8", marks=[dict(target, position_m=[2., 0, .5])]), changed)
        for scene, reason in [(changed, "map_session_changed"), ({}, "map_session_unavailable")]:
            with self.subTest(reason=reason):
                result = self.store.get(args, scene)
                self.assertEqual((result["status"], result["expected_session"], result["marks"]), (reason, "7", []))
                self.assertNotIn("contact_point", result)
                self.assertNotIn("relations", result)
        current = self.store.get(dict(args, expected_session="8"), changed)
        self.assertEqual(current["session"], "8")
        self.assertEqual(current["marks"][0]["map_position_m"], [2., 0, .5])

    def test_held_finger_contact_expiry_and_missing_link_preserve_marks(self):
        self.set_marks([dict(name="target", position_m=[1, 0, 0])])
        args = dict(names=["target","absent"], contact_point=dict(link="body/finger", offset_m=[0, 0, 0]))
        body = self.snap["body"]
        body["display_allowed"] = True
        body["links"][0].update(name="finger", hand_side="right", position_basis="uncalibrated_encoder_fk")
        hand = dict(fresh=False, held=True, geometry_available=True, sample_ns="100000000",
                    age_ms=905., read_span_ms=8., positions_raw=[1000, 998, 999, 106, 960, 971],
                    mapping="unitree_sim_uncalibrated")
        body["hands"] = {"right": hand}
        res = self.store.get(args, self.snap)
        contact = res["contact_point"]
        self.assertEqual(contact["position_m"], body["links"][0]["xyz"])
        self.assertTrue(contact["held"])
        self.assertFalse(contact["fresh"])
        self.assertEqual(contact["observation"]["hand_sample_ns"], "100000000")
        self.assertEqual(contact["observation"]["position_basis"], "uncalibrated_encoder_fk")
        self.assertEqual(contact["observation"]["hand_shape"], dict(
            positions_raw=hand["positions_raw"], mapping=hand["mapping"]))
        self.assertNotIn("normal_component_m", res["marks"][0]["from_contact"])
        self.assertTrue(res["marks"][0]["from_contact"]["held"])
        self.assertNotIn("joint_tick", contact["observation"])
        strict = self.store._query(self.store.data, args, self.snap, allow_held=False)
        self.assertEqual(strict["contact_point"]["status"], "unavailable")
        self.assertNotIn("from_contact", strict["marks"][0])
        self.assertNotIn("from_contact", res["marks"][1])
        expected = self.store.get(dict(names=args["names"]), self.snap)["marks"]
        expected[0].update(map_position_m=[1, 0, 0], map_state=expected[0]["state"],
                           map_quality=expected[0]["quality"])
        for cmd in [dict(args, body_time_basis="scan_aligned"),
                    dict(args, contact_point=dict(link="missing", offset_m=[0,0,0]))]:
            result = self.store.get(cmd, self.snap)
            self.assertEqual(result["contact_point"]["status"], "unavailable")
            self.assertEqual(result["marks"], expected)
        hand["age_ms"] = 86_400_001.
        res = self.store.get(args, self.snap)
        self.assertEqual(res["contact_point"]["status"], "unavailable")
        self.assertEqual(res["marks"], expected)
        with self.assertRaises(ValueError):
            validate_value(SCENE_SCHEMAS["get_spatial_marks"], dict(contact_point={"link":"finger"}))

    def test_held_relative_measurement_in_reads_only(self):
        self.set_marks([dict(name="a", position_m=[1,0,0]), dict(name="b",position_m=[2,0,0]),
                        dict(name="grip",mode="attached",position_m=[.75,-.1,.4],
                             parent_frame="body/R_hand_base_link",attachment_confirmed=True),
                        dict(name="tip",mode="relative",parent="grip",offset_m=[.05,0,0])])
        held=copy.deepcopy(self.snap)
        held["pose_ns"]="4000000000"
        held["body"].update(fresh=False,overlay_allowed=False,held=True,display_allowed=True,receipt_age_s=3.)
        args=dict(frame="body/R_hand_base_link",names=["a","b"],pairs=[["a","b"]])
        result=self.store.get(args,held)
        obs=result["frame_observation"]
        self.assertTrue(obs["held"])
        self.assertFalse(obs["fresh"])
        self.assertEqual(obs["retained_links"][args["frame"]]["joint_age_ms"],3005)
        self.assertEqual(obs["body_pose_ns"],self.snap["pose_ns"])
        self.assertEqual(obs["map_pose_ns"],held["pose_ns"])
        np.testing.assert_allclose(result["marks"][0]["position_m"],[.3,.1,-.4])
        self.assertEqual(result["marks"][0]["state"],"remembered")
        self.assertEqual(result["relations"][0]["state"],"remembered")
        attached=self.store.get(dict(names=["grip","tip"]),held)["marks"]
        self.assertTrue(all(p["held"] and p["state"]=="remembered" for p in attached))
        np.testing.assert_allclose(attached[1]["position_m"],[.8,-.1,.4])
        strict=self.store.get(dict(args,body_time_basis="scan_aligned"),held)
        self.assertIsNone(strict["marks"][0]["position_m"])
        with self.assertRaises(ValueError):
            self.store.set(dict(marks=[dict(name="bad",position_m=[1,0,0],frame=args["frame"])]),held)
        with self.assertRaises(ValueError):
            self.store.set(dict(marks=[dict(name="bad",mode="attached",position_m=[1,0,0],
                parent_frame=args["frame"],attachment_confirmed=True)]),held)
        for key,value in (("receipt_age_s",10.01),("session","8"),("display_allowed",False)):
            invalid=dict(held,body=dict(held["body"],**{key:value}))
            self.assertIsNone(self.store.get(args,invalid)["marks"][0]["position_m"])
        newer_base=dict(held,body=dict(held["body"],pose_ns=held["pose_ns"],status="held_joints"))
        merged=self.store.get(args,newer_base)["marks"][0]
        self.assertEqual(merged["state"],"remembered")
        self.assertEqual(merged["retained_links"][args["frame"]]["pose_minus_joint_ms"],3000.)
        newer_base["body"].update(pose_ns=str(1_000_000_000 + 12 * 3600_000_000_000), joint_age_ms=12*3600_000.)
        newer_base["pose_ns"]=newer_base["body"]["pose_ns"]
        long_hold=self.store.get(args,newer_base)["marks"][0]
        self.assertTrue(long_hold["held"])
        self.assertEqual(long_hold["retained_links"][args["frame"]]["pose_minus_joint_ms"],12*3600_000.)
        self.assertIsNone(self.store.get(dict(args,body_time_basis="scan_aligned"),newer_base)["marks"][0]["position_m"])
        newer_base["body"]["pose_ns"]=str(1_000_000_000 + 24 * 3600_000_000_000 + 1)
        self.assertIsNone(self.store.get(args,newer_base)["marks"][0]["position_m"])

    def test_finger_age_and_live_parent_are_checked_separately(self):
        self.set_marks([dict(name="target",position_m=[1,0,0])])
        now=copy.deepcopy(self.snap)
        body=now["body"]
        body["display_allowed"]=True
        body["links"][0].update(hand_side="right",name="right_finger")
        hand=dict(geometry_available=True,held=True,fresh=False,sample_ns="100000000",age_ms=905.,read_span_ms=8.)
        body["hands"]=dict(right=hand)
        args=dict(names=["target"],frame="body/right_finger")
        row=self.store.get(args,now)["marks"][0]
        self.assertEqual(row["state"],"remembered")
        self.assertEqual(row["retained_links"][args["frame"]]["hand_age_ms"],905.)
        for key,value in (("age_ms",86_400_001.),("held",False)):
            body["hands"]["right"]=dict(hand,**{key:value})
            self.assertIsNone(self.store.get(args,now)["marks"][0]["position_m"])
        body["hands"]["right"]=hand
        body["overlay_allowed"]=False
        self.assertIsNone(self.store.get(args,now)["marks"][0]["position_m"])

    def test_bridge_held_link_read_then_fresh_recovery(self):
        self.set_marks([dict(name="target",mode="fixed",position_m=[1,0,0])])
        cache=BodyCache()
        body=dict(self.snap["body"],schema_version=1,pose_source_age_ms=25.)
        args=dict(names=["target"],frame="body/R_hand_base_link")
        def receive(payload):
            cache.update(SimpleNamespace(data=json.dumps(payload)))
        with patch("scene_data.time.monotonic",return_value=10.):
            receive(body)
        with patch("scene_data.time.monotonic",return_value=13.):
            row=self.store.get(args,dict(self.snap,body=cache.view(self.snap)))["marks"][0]
            self.assertEqual(row["state"],"remembered")
            self.assertEqual(row["retained_links"][args["frame"]]["pose_age_ms"],3025.)
            receive(dict(body,pose_ns="4000000000",joint_ns="4000000000"))
            scene=dict(self.snap,pose_ns="4000000000")
            changed=self.store.get(args,dict(scene,body=cache.view(scene)))["marks"][0]
            self.assertEqual(changed["state"],"usable")
            self.assertNotIn("held",changed)

    def test_display_approved_age_and_alignment_gap_is_read_only(self):
        self.set_marks([dict(name="target",mode="fixed",position_m=[1,0,0])])
        scene=copy.deepcopy(self.snap)
        body=scene["body"]
        body.update(display_allowed=True,held=False,joint_age_ms=390.)
        args=dict(names=["target"],frame="body/R_hand_base_link")
        def check_remembered():
            row=self.store.get(args,scene)["marks"][0]
            self.assertEqual(row["state"],"remembered")
            self.assertTrue(row["held"])
            self.assertFalse(row["fresh"])
            np.testing.assert_allclose(row["position_m"],[.3,.1,-.4])
            with self.assertRaises(ValueError):
                self.store.set(dict(marks=[dict(name="new",frame=args["frame"],position_m=[1,0,0])]),scene)
        check_remembered()
        self.assertEqual(self.store.get(dict(args,body_time_basis="scan_aligned"),scene)["marks"][0]["state"],"usable")
        body["joint_age_ms"]=5.
        scene["pose_ns"]="1150000000"
        check_remembered()
        self.assertIsNone(self.store.get(dict(args,body_time_basis="scan_aligned"),scene)["marks"][0]["position_m"])
        scene["pose_ns"]=body["pose_ns"]
        body["links"][0].update(name="tip",hand_side="right")
        body["hands"]=dict(right=dict(age_ms=150.,fresh=True,held=False,geometry_available=True,
                                     sample_ns="850000000",read_span_ms=8.))
        args["frame"]="body/tip"
        check_remembered()
        self.assertIsNone(self.store.get(dict(args,body_time_basis="scan_aligned"),scene)["marks"][0]["position_m"])

    def test_batch_frames_relations_and_moving_robot(self):
        self.set_marks([dict(name="a", mode="fixed", frame="base", position_m=[.8, 0, 0]),
                        dict(name="b", mode="fixed", position_m=[1, 1, 0])])
        data = self.store.get(dict(frame="base", pairs=[["a", "b"]]), self.snap)
        np.testing.assert_allclose(data["marks"][0]["position_m"], [.8, 0, 0])
        self.assertAlmostEqual(data["relations"][0]["distance_m"], 1)
        moved = copy.deepcopy(self.snap)
        moved["base"] = dict(position=[.5, 0, 0], orientation=[0, 0, np.sqrt(.5), np.sqrt(.5)])
        a = self.store.get(dict(frame="base", names=["a"]), moved)["marks"][0]
        np.testing.assert_allclose(a["position_m"], [0, -.5, 0], atol=1e-12)

    def test_body_staleness_attachment_and_finger_gate(self):
        self.set_marks([dict(name="held", mode="attached", position_m=[.75, -.1, .4],
                            parent_frame="body/R_hand_base_link", attachment_confirmed=True)])
        moved = copy.deepcopy(self.snap)
        moved["body"]["links"][0]["xyz"][1] = .3
        held = self.store.get({}, moved)["marks"][0]
        np.testing.assert_allclose(held["position_m"], [.75, .3, .4])
        moved["body"]["joint_age_ms"] = 400
        self.assertEqual(self.store.get({}, moved)["marks"][0]["reason"], "stale_joint_sample")
        previous = self.store.get(dict(body_time_basis="scan_aligned"), moved)
        np.testing.assert_allclose(previous["marks"][0]["position_m"], [.75, .3, .4])
        self.assertGreaterEqual(previous["frame_observation"]["joint_age_ms"], 400)
        moved["body"]["joint_age_ms"] = 651
        self.assertEqual(self.store.get(dict(body_time_basis="scan_aligned"), moved)["marks"][0]["reason"],
                         "stale_joint_sample")
        finger = copy.deepcopy(self.snap)
        finger["body"]["links"][0]["hand_side"] = "right"
        finger["body"]["hands"] = dict(right=dict(fresh=True, geometry_available=True, read_span_ms=30, sample_ns="800000000"))
        self.assertEqual(self.store.get({}, finger)["marks"][0]["reason"], "hand_time_unaligned")
        with self.assertRaisesRegex(ValueError, "confirmed"):
            self.set_marks([dict(name="unconfirmed", mode="attached", position_m=[1, 0, 0], parent_frame="body/R_hand_base_link")])

    def test_idempotency_persistence_atomic_failure_and_cycles(self):
        args = dict(request_id="one", marks=[dict(name="a", mode="fixed", position_m=[1, 0, 0])])
        first = self.store.set(args, self.snap)
        self.assertEqual(first, TaskMarks(self.path).set(args, self.snap))
        with self.assertRaisesRegex(ValueError, "request_id_conflict"):
            self.store.set(dict(args, marks=[dict(name="b", position_m=[0, 0, 0])]), self.snap)
        with self.assertRaisesRegex(ValueError, "cyclic"):
            self.set_marks([dict(name="x", mode="relative", parent="y"), dict(name="y", mode="relative", parent="x")])
        self.assertEqual(len(self.store.get({}, self.snap)["marks"]), 1)
        original = self.path.read_bytes()
        with patch("task_marks.os.replace", side_effect=OSError("disk failure")):
            with self.assertRaises(OSError):
                self.set_marks([dict(name="b", mode="fixed", position_m=[2, 0, 0])])
        self.assertEqual(original, self.path.read_bytes())
        self.assertEqual(len(self.store.get({}, self.snap)["marks"]), 1)

    def test_relative_delete_and_session_migration(self):
        self.set_marks([dict(name="contact", mode="fixed", position_m=[1, 0, 0], normal=[-1, 0, 0]),
                        dict(name="approach", mode="relative", parent="contact", normal_offset_m=.06)])
        self.assertEqual(self.store.remove(dict(names=["contact"]), self.snap)["status"], "dependent_marks")
        changed = snapshot(session="8")
        self.assertEqual(self.store.get({}, changed)["marks"][0]["reason"], "map_session_changed")
        self.store.rebase(dict(from_session="7", alignment_verified=True,
                               transform=dict(xyz=[2, 0, 0], quat_xyzw=[0, 0, 0, 1])), changed)
        positions = self.store.get({}, changed)["marks"]
        np.testing.assert_allclose(positions[1]["position_m"], [2.94, 0, 0])
        self.store.remove(dict(names=["contact"], dependents="freeze"), changed)
        np.testing.assert_allclose(self.store.get({}, changed)["marks"][0]["position_m"], [2.94, 0, 0])

    def refine(self, count=20, start=1_000_000_000, **plane_options):
        for index in range(count):
            stamp = start + index * 200_000_000
            # The sensor approaches and shifts laterally while the registered
            # world plane stays fixed. All queries retain gravity-map geometry.
            self.store.observe("7", stamp, plane(index, **plane_options), [.02 * index, .001 * index, 0])
        return stamp

    def test_normal_refinement_updates_derived_preserves_tangent_and_duplicates(self):
        self.set_marks([dict(name="contact", position_m=[.995, 0, 0], normal=[-1, 0, 0]),
                        dict(name="approach", mode="relative", parent="contact", normal_offset_m=.06)])
        last = self.refine(tilt=.12)
        rows = self.store.get(dict(diagnostics=True), snapshot(last))["marks"]
        self.assertEqual(rows[0]["quality"], "refined_normal")
        self.assertLess(abs(rows[0]["position_m"][0] - 1), .001)
        np.testing.assert_allclose(rows[0]["position_m"][1:], [0, 0], atol=1e-12)
        np.testing.assert_allclose(np.array(rows[0]["position_m"]) - rows[1]["position_m"], [.06, 0, 0])
        before = self.path.read_bytes()
        self.assertEqual(self.store.observe("7", last, plane(), [0, 0, 0])["status"], "duplicate")
        self.assertEqual(before, self.path.read_bytes())
        self.assertEqual(TaskMarks(self.path).observe("7", last, plane(), [0, 0, 0])["status"], "duplicate")
        self.assertEqual(len(self.store.surface_models("7")), 1)

    def test_six_and_eight_visible_marks_keep_fresh_evidence_and_scan_groups(self):
        for count in (6, 8):
            self.store = TaskMarks(Path(self.directory.name) / f"fair-{count}.json")
            self.set_marks([dict(name=str(i), position_m=[.997, i * .25, 0], normal=[-1, 0, 0]) for i in range(count)])
            for scan in range(48):
                stamp = 1_000_000_000 + scan * 200_000_000
                points = np.concatenate([plane(seed=scan * 11 + i) + [0, i * .25, 0] for i in range(count)])
                self.store.observe("7", stamp, points, [0, 0, 0])
                self.assertLessEqual(len(self.store.active_regions("7")), 4)
                if scan >= 16:
                    current = self.store.get({}, snapshot(stamp))["marks"]
                    self.assertTrue(all(row["state"] == "usable" for row in current), (count, scan, current))
            rows = self.store.get(dict(diagnostics=True), snapshot(stamp))["marks"]
            for row in rows:
                self.assertGreaterEqual(len(row["details"]["surface"]["groups"]), 2, row["name"])
                self.assertLess(abs(row["position_m"][0] - 1), .001)
            self.assertEqual(len(self.store.runtime), count)

    def test_more_visible_marks_than_freshness_budget_degrade_truthfully(self):
        count = 12
        self.set_marks([dict(name=str(i), position_m=[1, i * .25, 0], normal=[-1, 0, 0]) for i in range(count)])
        remembered = 0
        for scan in range(48):
            stamp = 1_000_000_000 + scan * 200_000_000
            points = np.concatenate([plane(seed=scan * 13 + i) + [0, i * .25, 0] for i in range(count)])
            self.store.observe("7", stamp, points, [0, 0, 0])
            if scan >= 24:
                rows = self.store.get(dict(diagnostics=True), snapshot(stamp))["marks"]
                for row in rows:
                    if row["state"] == "remembered":
                        remembered += 1
                        self.assertGreater(stamp - int(row["details"]["last_observation_ns"]), 2_000_000_000)
        self.assertGreater(remembered, 0)
        self.assertTrue(all(int(row["details"]["last_observation_ns"]) > 0 for row in rows))

    def test_occluded_remembered_and_repeated_free_space_needs_view(self):
        self.set_marks([dict(name="contact", position_m=[1, 0, 0], normal=[-1, 0, 0])])
        last = self.refine()
        before = self.store.get({}, snapshot(last))["marks"][0]["position_m"]
        self.store.observe("7", last + 200_000_000, plane(x=.6), [0, 0, 0])
        hidden = self.store.get({}, snapshot(last + 200_000_000))["marks"][0]
        self.assertEqual(hidden["state"], "remembered")
        self.assertEqual(hidden["position_m"], before)
        for index in range(3):
            self.store.observe("7", last + (index + 2) * 200_000_000, plane(x=1.15), [0, 0, 0])
        missing = self.store.get({}, snapshot(last + 800_000_000))["marks"][0]
        self.assertEqual(missing["state"], "needs_view")
        self.assertEqual(missing["position_m"], before)

    def test_curvature_and_thin_layers_do_not_flatten_or_jump(self):
        self.set_marks([dict(name="contact", position_m=[1, 0, 0], normal=[-1, 0, 0])])
        curved = plane(noise=.0002)
        curved[:, 0] = 1 + .20 - np.sqrt(.20**2 - curved[:, 1]**2)
        self.store.observe("7", 1_000_000_000, curved, [0, 0, 0])
        mark = self.store.get(dict(diagnostics=True), self.snap)["marks"][0]
        self.assertEqual(mark["state"], "needs_view")
        self.assertEqual(mark["details"]["surface"]["status"], "curved_surface_unsupported")
        self.assertEqual(mark["position_m"], [1, 0, 0])
        mixed = np.concatenate((plane(x=.98, noise=.001), plane(seed=2, x=1.02, noise=.001)))
        self.store.observe("7", 1_200_000_000, mixed, [0, 0, 0])
        self.assertEqual(self.store.get({}, self.snap)["marks"][0]["state"], "needs_view")
        self.assertEqual(self.store.surface_models("7"), [])

    def test_fresh_source_needs_new_groups_and_invalid_inputs_are_atomic(self):
        self.set_marks([dict(name="contact", position_m=[1, 0, 0], normal=[-1, 0, 0])])
        last = self.refine()
        self.store.observe("7", last + 200_000_000, plane(), [0, 0, 0], source_id="new", reset=True)
        mark = self.store.get(dict(diagnostics=True), snapshot(last + 200_000_000))["marks"][0]
        self.assertEqual(mark["details"]["surface"]["groups"], [])
        with self.assertRaises(ValueError):
            self.store.observe("7", last + 400_000_000, [[float("nan"), 0, 0]], [0, 0, 0])
        with self.assertRaises(ValueError):
            self.set_marks([dict(name="bad", position_m=[0, 0, float("inf")])])
        self.assertEqual(len(self.store.get({}, self.snap)["marks"]), 1)

    def test_pixel_retry_precedes_expired_view_resolution(self):
        args = dict(request_id="pixel", marks=[dict(name="p", mode="fixed", view_ref="view", pixel=[10, 20])])
        def resolve(value):
            return dict(name=value["name"], mode="fixed", frame="map", position_m=[1, 2, 3])
        result = self.store.set(args, self.snap, resolve_pixel=resolve)
        with patch.object(self, "assertFalse", side_effect=AssertionError("should not resolve")):
            self.assertEqual(result, self.store.set(args, snapshot(session="8"), resolve_pixel=lambda value: self.assertFalse(True)))

    def test_fresh_scene_required_and_windows_replace_retried(self):
        stale = dict(self.snap, fresh=False)
        with self.assertRaisesRegex(ValueError, "fresh_scene_required"):
            self.store.set(dict(marks=[dict(name="p", mode="fixed", position_m=[1, 0, 0])]), stale)
        import os
        actual_replace = os.replace
        calls = []
        def transient(a, b):
            calls.append(1)
            if len(calls) < 3:
                raise PermissionError("reader still open")
            actual_replace(a, b)
        with patch("task_marks.os.replace", side_effect=transient):
            self.set_marks([dict(name="p", mode="fixed", position_m=[1, 0, 0])])
        self.assertEqual(len(calls), 3)
        self.assertEqual(TaskMarks(self.path).get({}, self.snap)["marks"][0]["name"], "p")

    def test_frozen_curved_constraint_keeps_tangent_and_moves_derived_atomically(self):
        self.set_marks([dict(name="surface", position_m=[1, 0, 0], normal=[-1, 0, 0]),
                        dict(name="approach", mode="relative", parent="surface", normal_offset_m=.06),
                        dict(name="fixed", mode="fixed", position_m=[1, 0, 0])])
        class Frozen:
            def constraint(self, position_m, normal=None):
                return dict(status="ok", session="7", version=4, position_m=[1.003, 0, 0],
                            normal=[-1, 0, 0], model_kind="quadratic", normal_shift_m=-.003)
        self.store.refine(Frozen())
        rows = {m["name"]: m for m in self.store.get({}, self.snap)["marks"]}
        np.testing.assert_allclose(rows["surface"]["position_m"], [1.003, 0, 0])
        np.testing.assert_allclose(rows["approach"]["position_m"], [.943, 0, 0])
        self.assertEqual(rows["fixed"]["position_m"], [1, 0, 0])
        self.assertEqual(rows["surface"]["quality"], "refined_quadratic")
        revision = self.store.data["revision"]
        self.assertEqual(self.store.refine(Frozen())["updated"], 0)
        self.assertEqual(self.store.data["revision"], revision)
        class InvalidFrozen(Frozen):
            def constraint(self, position_m, normal=None):
                result = super().constraint(position_m, normal)
                result["position_m"][1] += .003
                return result
        with self.assertRaisesRegex(ValueError, "invalid constrained"):
            self.store.refine(InvalidFrozen())
        self.assertEqual(self.store.data["revision"], revision)

    def test_background_surface_model_and_marks_share_frozen_constraint(self):
        from task_surface_map import SurfaceMap
        rng = np.random.default_rng(90)
        model = SurfaceMap(max_patches=96, patches_per_frame=96, fits_per_frame=16)
        for index in range(24):
            points = np.column_stack((1.26 + rng.normal(0, .003, 1400), rng.uniform(.02, .58, 1400), rng.uniform(.02, .58, 1400)))
            model.observe("7", 1_000_000_000 + index * 600_000_000, points, [0, 0, .3])
        self.set_marks([dict(name="target", position_m=[1.257, .3, .3], normal=[-1, 0, 0])])
        frozen = model.freeze("7")
        expected = frozen.constraint([1.257, .3, .3], normal=[-1, 0, 0])
        self.assertEqual(expected["status"], "ok")
        report = self.store.refine(frozen)
        self.assertEqual(report["model_version"], expected["version"])
        result = self.store.get({}, self.snap)["marks"][0]
        np.testing.assert_allclose(result["position_m"], expected["position_m"])
        np.testing.assert_allclose(result["position_m"][1:], [.3, .3], atol=1e-12)

    def test_unsupported_model_restores_recent_independent_same_source_estimate(self):
        self.set_marks([dict(name="target", position_m=[.997, 0, 0], normal=[-1, 0, 0]),
                        dict(name="approach", mode="relative", parent="target", normal_offset_m=.06)])
        last = self.refine()
        independent = self.store.get({}, snapshot(last))["marks"][0]["position_m"]
        model = SimpleNamespace(constraint=lambda *a, **k: dict(status="ok", session="7", version=1,
            position_m=[1.002, 0, 0], normal=[-1, 0, 0], model_kind="plane"))
        unsupported = SimpleNamespace(constraint=lambda *a, **k: dict(status="unsupported", session="7", version=2))
        self.store.refine(model)
        self.assertEqual(self.store.get({}, snapshot(last))["marks"][0]["position_m"], [1.002, 0, 0])
        self.store.refine(unsupported)
        result = self.store.get(dict(diagnostics=True), snapshot(last))["marks"]
        self.assertEqual(result[0]["quality"], "refined_normal")
        self.assertEqual(result[0]["state"], "usable")
        np.testing.assert_array_equal(result[0]["position_m"], independent)
        np.testing.assert_allclose(np.array(result[0]["position_m"]) - result[1]["position_m"], [.06, 0, 0])
        self.assertFalse(result[0]["details"]["surface"]["external_refinement"])
        self.store.refine(model)
        # Advancing source time while the target is occluded cannot restore it.
        self.store.observe("7", last + 200_000_000, plane(x=.6), [0, 0, 0])
        self.store.refine(unsupported)
        hidden = self.store.get({}, snapshot(last + 200_000_000))["marks"][0]
        self.assertEqual(hidden["state"], "remembered")
        self.assertEqual(hidden["quality"], "coarse")
        self.assertEqual(hidden["position_m"], [1.002, 0, 0])
        # A newly supported scan does not renew a six-second-old estimate.
        self.store.observe("7", last + 6_000_000_000, plane(), [0, 0, 0])
        self.store.refine(unsupported)
        stale = self.store.get({}, snapshot(last + 6_000_000_000))["marks"][0]
        self.assertEqual(stale["quality"], "coarse")
        self.assertEqual(stale["position_m"], [1.002, 0, 0])
        # One scan from another publisher does not reuse the preceding estimate.
        self.store.observe("7", last + 6_200_000_000, plane(), [0, 0, 0], source_id="replacement")
        self.store.refine(unsupported)
        changed = self.store.get(dict(diagnostics=True), snapshot(last + 6_200_000_000))["marks"][0]
        self.assertNotEqual(changed["quality"], "refined_normal")
        self.assertNotIn("normal_estimate", changed["details"]["surface"])

    def test_conflict_and_passed_through_require_two_new_groups_before_recovery(self):
        self.set_marks([dict(name="target", position_m=[.997, 0, 0], normal=[-1, 0, 0])])
        last = self.refine(count=23)
        model = SimpleNamespace(constraint=lambda *a, **k: dict(status="ok", session="7", version=2,
            position_m=[1.002, 0, 0], normal=[-1, 0, 0], model_kind="plane"))
        conflict = SimpleNamespace(constraint=lambda *a, **k: dict(status="conflict", session="7", version=1))
        self.store.refine(conflict)
        retained = self.store.get({}, snapshot(last))["marks"][0]["position_m"]
        self.store.refine(model)
        self.assertEqual(self.store.get({}, snapshot(last))["marks"][0]["state"], "needs_view")
        self.assertEqual(self.store.get({}, snapshot(last))["marks"][0]["position_m"], retained)
        for index in range(10):
            stamp = last + (index + 1) * 200_000_000
            self.store.observe("7", stamp, plane(index), [0, 0, 0])
            if index < 9:
                self.assertEqual(self.store.get({}, snapshot(stamp))["marks"][0]["state"], "needs_view")
        self.assertEqual(self.store.get({}, snapshot(stamp))["marks"][0]["state"], "usable")
        for index in range(3):
            self.store.observe("7", stamp + (index + 1) * 200_000_000, plane(x=1.15), [0, 0, 0])
        self.store.refine(model)
        gone = self.store.get({}, snapshot(stamp + 600_000_000))["marks"][0]
        self.assertEqual(gone["state"], "needs_view")
        self.assertNotEqual(gone["position_m"], [1.002, 0, 0])
        self.store.observe("7", stamp + 800_000_000, plane(x=.6), [0, 0, 0])
        self.assertEqual(self.store.get({}, snapshot(stamp + 800_000_000))["marks"][0]["state"], "needs_view")
        self.store.observe("7", stamp + 1_000_000_000, np.empty((0, 3)), [0, 0, 0])
        self.assertEqual(self.store.get({}, snapshot(stamp + 1_000_000_000))["marks"][0]["state"], "needs_view")

    def test_reset_clears_independent_support_for_unscheduled_anchors(self):
        self.set_marks([dict(name=str(i), position_m=[.997, i * .25, 0], normal=[-1, 0, 0]) for i in range(8)])
        for scan in range(48):
            stamp = 1_000_000_000 + scan * 200_000_000
            points = np.concatenate([plane(seed=scan * 11 + i) + [0, i * .25, 0] for i in range(8)])
            self.store.observe("7", stamp, points, [0, 0, 0])
        before = self.store.get(dict(diagnostics=True), snapshot(stamp))["marks"]
        self.assertTrue(all("normal_estimate" in m["details"]["surface"] for m in before))
        self.store = TaskMarks(self.path)
        committed = int(self.store.data["observations"]["7:registered"])
        reset = self.store.observe("7", committed, points, [0, 0, 0], reset=True)
        self.assertEqual(reset["status"], "duplicate")
        self.assertEqual(reset["updated"], 8)
        discarded = TaskMarks(self.path).get(dict(diagnostics=True), snapshot(stamp))["marks"]
        self.assertTrue(all(m["details"]["last_observation_ns"] == "0" for m in discarded))
        self.assertTrue(all(m["details"]["surface"]["groups"] == [] for m in discarded))
        revision = self.store.data["revision"]
        self.store.observe("7", committed, points, [0, 0, 0], reset=True)
        self.assertEqual(self.store.data["revision"], revision)
        self.store.observe("7", stamp + 200_000_000, points, [0, 0, 0])
        rows = self.store.get(dict(diagnostics=True), snapshot(stamp + 200_000_000))["marks"]
        self.assertTrue(all(m["details"]["surface"]["groups"] == [] for m in rows))
        self.assertTrue(all("normal_estimate" not in m["details"]["surface"] for m in rows))
        self.assertTrue(all(m["quality"] == "coarse" for m in rows))
        self.assertEqual(sum(m["details"]["last_observation_ns"] == "0" for m in rows), 4)

    def test_known_rigid_group_rotation_updates_unobserved_members_and_relative(self):
        coords = [[1, 0, 0], [1, .1, 0], [1, 0, .1], [1, .1, .1], [1, .04, .03]]
        marks = [dict(name=str(i), mode="rigid", group="door", position_m=p, normal=[-1, 0, 0]) for i, p in enumerate(coords)]
        marks.append(dict(name="approach", mode="relative", parent="4", normal_offset_m=.06))
        self.set_marks(marks)
        angle = .2
        rotate = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        target = np.array(coords) @ rotate.T + [.05, -.05, 0]
        update = [dict(name=str(i), mode="rigid", group="door", position_m=p.tolist()) for i, p in enumerate(target[:4])]
        result = self.set_marks(update)
        self.assertEqual(result["groups"][0]["validation"], "leave_one_out")
        data = {m["name"]: m for m in self.store.get({}, self.snap)["marks"]}
        np.testing.assert_allclose(data["4"]["position_m"], target[4], atol=1e-8)
        np.testing.assert_allclose(data["approach"]["position_m"], target[4] + rotate @ [-.06, 0, 0], atol=1e-8)
        hidden = {m["name"]: m for m in self.store.get({}, snapshot(4_000_000_000))["marks"]}
        self.assertEqual(hidden["4"]["state"], "remembered")
        np.testing.assert_allclose(hidden["4"]["position_m"], target[4], atol=1e-8)
        update[0]["position_m"][0] += .04
        rejected = self.set_marks(update)
        self.assertEqual(rejected["groups"][0]["status"], "rigid_correspondence_conflict")
        retained = {m["name"]: m for m in self.store.get({}, self.snap)["marks"]}
        self.assertEqual(retained["4"]["state"], "needs_view")
        np.testing.assert_allclose(retained["4"]["position_m"], target[4], atol=1e-8)

    def test_collinear_rigid_correspondences_reject(self):
        marks = [dict(name=str(i), mode="rigid", group="line", position_m=[1, i * .1, 0]) for i in range(3)]
        self.set_marks(marks)
        for m in marks:
            m["position_m"][0] += .05
        result = self.set_marks(marks)
        self.assertEqual(result["groups"][0]["status"], "rigid_correspondences_collinear")
        self.assertTrue(all(m["state"] == "needs_view" for m in result["marks"]))


class ObservationTests(unittest.TestCase):
    def admit(self, q, stamp, session="7", tracking=True):
        pose = [0, 0, 0, 0, 0, 0, 1]
        q.add("cloud", stamp, np.array([[1, 2, 3], [4, 5, 6]], dtype="<f4"))
        q.add("session", stamp, (session, pose))
        q.add("health", stamp, tracking)
        q.add("odom", stamp, pose)
        q.add("lidar", stamp, [.01, .02, .30, 0, 0, 0, 1])

    def test_binary_payload_cursors_gaps_and_restart(self):
        q = ObservationQueue()
        self.assertEqual(q.read()[0]["Observation-Status"], "idle")
        for i in range(10):
            self.admit(q, i + 1)
        headers, payload = q.read()
        self.assertEqual(headers["Observation-Sequence"], "10")
        np.testing.assert_equal(np.frombuffer(payload, dtype="<f4").reshape(-1, 3), [[1, 2, 3], [4, 5, 6]])
        self.assertEqual(q.read(1)[0]["Observation-Status"], "gap")
        self.assertEqual(q.read(10)[0]["Observation-Status"], "idle")
        generation = q.generation
        q.reset("restart")
        self.admit(q, 20)
        self.assertEqual(q.read(10, generation)[0]["Observation-Status"], "reset")
        self.assertEqual(q.read(10)[0]["Observation-Status"], "reset")

    def test_join_health_session_and_budget(self):
        q = ObservationQueue()
        self.admit(q, 1, tracking=False)
        self.assertEqual(q.read()[0]["Observation-Status"], "idle")
        self.admit(q, 2)
        generation = q.generation
        self.admit(q, 3, session="8")
        self.assertNotEqual(generation, q.generation)
        # Session change clears unmatched old-source components. The next full
        # aligned tuple provides the first usable scan in the new generation.
        self.admit(q, 4, session="8")
        self.assertEqual(q.read()[0]["Session"], "8")
        for i in range(20):
            q.add("cloud", 100 + i, np.zeros((90000, 3), dtype="<f4"))
        self.assertLessEqual(sum(v.get("cloud", np.empty(0)).nbytes for v in q.pending.values()), q.BUDGET)

    def test_cloud_layout_and_foxy_single_argument_callback(self):
        fields = [SimpleNamespace(name=name, offset=index * 4, datatype=7, count=1) for index, name in enumerate("xyz")]
        message = SimpleNamespace(height=1, width=2, point_step=16, row_step=32, is_bigendian=False,
                                  data=np.array([[1, 2, 3, 99], [4, 5, 6, 98]], dtype="<f4").tobytes(), fields=fields)
        np.testing.assert_equal(cloud_xyz(message), [[1, 2, 3], [4, 5, 6]])
        message.is_bigendian = True
        with self.assertRaises(ValueError):
            cloud_xyz(message)
        stream = ObservationStream.__new__(ObservationStream)
        ObservationQueue.__init__(stream)
        stream.endpoints = None
        callback = stream._callback("cloud")
        self.assertEqual(len(inspect.signature(callback).parameters), 1)
        callback(message)
        stream.endpoints = {"cloud": "unique"}
        stream.started = 0
        stream.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)))
        health = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0), frame_id="map"), tracking_valid=True)
        stream._callback("health")(health)
        self.assertIs(stream.pending[1_000_000_000]["health"], True)
        health.header.frame_id = "wrong"
        stream._callback("health")(health)
        self.assertEqual(len(stream.pending), 1)


if __name__ == "__main__":
    unittest.main()
