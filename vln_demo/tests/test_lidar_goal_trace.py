"""Coordinate-correct derived log pictures, without ROS or real model calls."""
import copy
import io
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PIL import Image, ImageDraw
from agent_harness.lidar_fused import SELECTION_GUIDANCE
from agent_harness.lidar_goal_trace import (
    MODEL_TARGET, SNAPSHOT_ACTIVE, SNAPSHOT_START, GoalOverlayUnavailable,
    render_goal_overlay, snapshot_start, _textbbox,
)


def png(width=960, height=720):
    output = io.BytesIO()
    Image.new("RGB", (width, height), (45, 51, 59)).save(output, format="PNG")
    return output.getvalue()


class LidarGoalTraceTests(unittest.TestCase):
    def test_legacy_pillow_font_metrics_preserve_draw_position(self):
        class OldDraw:
            def textsize(self, text, font):
                return (42, 19)
        self.assertEqual(_textbbox(OldDraw(), (7, 8), "label", None), (7, 8, 49, 27))

    def setUp(self):
        self.image = png()
        self.metadata = {
            "map_session_id": "map-one", "snapshot_id": "map-one:17", "view": "overview",
            "frame_id": "map", "observation_stamp_ns": 1700000000123456789,
            "pose": {"x": 0.0, "y": 0.0, "yaw": 0.0},
            "views": {"overview": {"xmin": -8.6, "xmax": 8.6, "ymin": -5.4, "ymax": 5.4,
                                    "pixels_per_metre": 50.0, "x_right": True, "y_up": True}},
        }
        self.arguments = {"x": 2.0, "y": 3.0, "reason": "next task waypoint"}
        self.receipt = {"ok": True, "accepted": True, "goal_id": "new-goal", "map_session_id": "map-one"}

    def render(self, **changes):
        return render_goal_overlay(changes.get("image", self.image),
                                   changes.get("metadata", self.metadata),
                                   changes.get("arguments", self.arguments),
                                   changes.get("receipt", self.receipt),
                                   snapshot_active=changes.get("snapshot_active"))

    def test_world_coordinate_marker_uses_y_up_and_original_scale(self):
        output, details = self.render()
        self.assertAlmostEqual(details["target_pixel"][0], 590)
        self.assertAlmostEqual(details["target_pixel"][1], 185)
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.getpixel((590, 185)), MODEL_TARGET)
            self.assertEqual(image.width, 960)
            self.assertGreater(image.height, 720)
        self.assertEqual(details["source_snapshot_id"], "map-one:17")
        self.assertEqual(details["observation_stamp_ns"], self.metadata["observation_stamp_ns"])
        self.assertEqual(details["status"], "accepted")
        self.assertTrue(details["accepted_is_not_arrival"])
        self.assertTrue(any("不是避障规划路径" in line for line in details["legend_lines"]))
        self.assertIn(SELECTION_GUIDANCE, details["legend_lines"])
        self.assertNotIn("Pocket", "\n".join(details["legend_lines"]))

    def test_negative_world_coordinates_keep_the_same_orientation(self):
        output, details = self.render(arguments={"x": -2.0, "y": -3.0})
        self.assertAlmostEqual(details["target_pixel"][0], 390)
        self.assertAlmostEqual(details["target_pixel"][1], 485)
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.getpixel((390, 485)), MODEL_TARGET)

    def test_archived_waypoint_is_labelled_as_an_intermediate(self):
        _, details = self.render(arguments={**self.arguments, "archive_kind": "intermediate", "waypoint_id": "door"})
        self.assertEqual(details["point_kind"], "intermediate")
        self.assertEqual(details["waypoint_id"], "door")
        self.assertTrue(any("中间点" in text and "door" in text for text in details["legend_lines"]))

    def test_plot_rect_metadata_overrides_legacy_layout(self):
        metadata = copy.deepcopy(self.metadata)
        metadata["views"]["overview"].update(
            xmin=0, xmax=16, ymin=0, ymax=14, pixels_per_metre=10,
            plot_rect={"left": 20, "top": 30, "right": 180, "bottom": 170})
        metadata["pose"] = {"x": 0, "y": 0}
        output, details = self.render(image=png(200, 200), metadata=metadata, arguments={"x": 8, "y": 7})
        self.assertEqual(details["target_pixel"], [100, 100])
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.getpixel((100, 100)), MODEL_TARGET)

    def test_adaptive_portrait_and_landscape_keep_requested_metric_target(self):
        for width, height in [(368, 960), (960, 440)]:
            with self.subTest(size=(width, height)):
                metadata = copy.deepcopy(self.metadata)
                scale = 12.0
                left, top, right, bottom = 60, 65, width-40, height-115
                xmin, ymax = -10.25, 30.0
                metadata["views"]["overview"].update(
                    xmin=xmin, xmax=xmin+(right-left)/scale,
                    ymax=ymax, ymin=ymax-(bottom-top)/scale,
                    pixels_per_metre=scale, plot_rect=[left, top, right, bottom])
                target = {"x": 8.0, "y": 3.7}
                output, details = self.render(image=png(width, height), metadata=metadata, arguments=target)
                px, py = details["target_pixel"]
                self.assertAlmostEqual(xmin+(px-left)/scale, target["x"])
                self.assertAlmostEqual(ymax-(py-top)/scale, target["y"])
                self.assertEqual(details["requested"], target)
                self.assertEqual(details["source_image_size"], [width, height])
                self.assertAlmostEqual(details["scale_x"], details["scale_y"])
                with Image.open(io.BytesIO(output)) as image:
                    self.assertEqual(image.width, width)

    def test_circle_target_inside_bbox_but_outside_disk_uses_circle_edge(self):
        metadata = copy.deepcopy(self.metadata)
        metadata["views"]["overview"].update(
            xmin=-25., xmax=25., ymin=-25., ymax=25., pixels_per_metre=10.,
            plot_rect=[60,65,560,565], view_shape="circle",
            circle={"x":0., "y":0., "radius_m":25.})
        for point, visible in [({"x":8., "y":3.7},True), ({"x":20., "y":20.},False)]:
            with self.subTest(point=point):
                _,d=self.render(image=png(600,680),metadata=metadata,arguments=point)
                self.assertEqual(d["target_visible"],visible)
                self.assertEqual(d["requested"],point)
                px,py=d["target_pixel"]
                self.assertAlmostEqual(-25+(px-60)/10,point["x"])
                self.assertAlmostEqual(25-(py-65)/10,point["y"])
                if not visible:
                    mx,my=d["marker_pixel"]
                    # A small direction marker stays just inside the unchanged
                    # circular view rather than using a large inset/triangle.
                    self.assertGreater(((mx-310)**2+(my-315)**2)**.5,240.)
                    self.assertLess(((mx-310)**2+(my-315)**2)**.5,250.)

    def test_out_of_frame_target_is_an_edge_marker_not_a_rescaled_map(self):
        output, details = self.render(arguments={"x": 100.0, "y": 0.0})
        self.assertFalse(details["target_visible"])
        self.assertGreater(details["target_pixel"][0], 960)
        self.assertLessEqual(details["marker_pixel"][0], 920)
        self.assertEqual(details["bounds"]["xmin"], -8.6)
        self.assertEqual(details["source_image_size"], [960, 720])
        self.assertTrue(any("范围外" in line for line in details["legend_lines"]))
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.width, 960)
            self.assertEqual(image.getpixel(tuple(round(v) for v in details["marker_pixel"])), MODEL_TARGET)

    def test_offscreen_in_all_quadrants_has_bounded_marker_coordinates(self):
        for x, y in [(100, 100), (-100, 100), (-100, -100), (100, -100)]:
            with self.subTest(x=x, y=y):
                _, details = self.render(arguments={"x": x, "y": y})
                self.assertFalse(details["target_visible"])
                px, py = details["marker_pixel"]
                self.assertTrue(60 <= px <= 920 and 65 <= py <= 605)

    def test_extreme_finite_offscreen_targets_keep_true_projection_and_bounded_drawing(self):
        for x, y in [(1e9, 0), (-1e9, 0), (0, 1e9), (0, -1e9), (1e9, -1e9)]:
            with self.subTest(x=x, y=y):
                _, details = self.render(arguments={"x": x, "y": y})
                self.assertEqual(details["requested"], {"x": x, "y": y})
                self.assertTrue(details["target_outside_view"])
                self.assertTrue(details["marker_is_direction_only"])
                u, v = details["target_pixel"]
                self.assertAlmostEqual(-8.6+(u-60)/50, x)
                self.assertAlmostEqual(5.4-(v-65)/50, y)
                mx, my = details["marker_pixel"]
                self.assertTrue(60 <= mx <= 920 and 65 <= my <= 605)
                self.assertTrue(details["intent_line_drawn"])

    def test_outside_target_without_pose_does_not_invent_an_intention_start(self):
        metadata = copy.deepcopy(self.metadata)
        metadata.pop("pose")
        _, details = self.render(metadata=metadata, arguments={"x": 100, "y": 100})
        self.assertFalse(details["decision_start"]["available"])
        self.assertFalse(details["intent_line_drawn"])
        self.assertEqual(details["intention_line"]["points_map"], [])
        self.assertEqual(details["requested"], {"x": 100, "y": 100})
        self.assertTrue(details["marker_is_direction_only"])
        self.assertIsNone(details["target_in_full_source"])
        self.assertIsNone(details["target_full_source_pixel"])

    def test_overflowing_projection_is_an_explicit_render_error(self):
        metadata = copy.deepcopy(self.metadata)
        metadata["views"]["overview"].update(xmin=0., xmax=1e-302, ymin=0., ymax=1e-302,
                                                  plot_rect=[0, 0, 100, 100],
                                                  pixels_per_metre=1e304)
        with self.assertRaises(GoalOverlayUnavailable) as caught:
            self.render(metadata=metadata, arguments={"x": 1e9, "y": 0})
        self.assertEqual(caught.exception.code, "invalid_goal_projection")

    def test_source_image_and_metadata_are_not_mutated(self):
        source = bytes(self.image)
        metadata, arguments, receipt = map(copy.deepcopy, (self.metadata, self.arguments, self.receipt))
        output, details = self.render()
        self.assertEqual(source, self.image)
        self.assertEqual(metadata, self.metadata)
        self.assertEqual(arguments, self.arguments)
        self.assertEqual(receipt, self.receipt)
        details["bounds"]["xmin"] = -999
        self.assertEqual(self.metadata["views"]["overview"]["xmin"], -8.6)
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.getpixel((950, 10)), (45, 51, 59))

    def test_map_session_mismatch_is_never_drawn(self):
        with self.assertRaises(GoalOverlayUnavailable) as caught:
            self.render(receipt={**self.receipt, "map_session_id": "another-map"})
        self.assertEqual(caught.exception.code, "map_session_mismatch")

    def test_missing_map_session_is_explicitly_unavailable(self):
        metadata = copy.deepcopy(self.metadata)
        del metadata["map_session_id"]
        with self.assertRaises(GoalOverlayUnavailable) as caught:
            self.render(metadata=metadata)
        self.assertEqual(caught.exception.code, "missing_map_session")

    def test_missing_bounds_uses_no_guessed_projection(self):
        metadata = copy.deepcopy(self.metadata)
        del metadata["views"]
        with self.assertRaises(GoalOverlayUnavailable) as caught:
            self.render(metadata=metadata)
        self.assertEqual(caught.exception.code, "missing_map_bounds")

    def test_invalid_axes_bounds_scale_and_rect_are_rejected(self):
        changes = [({"y_up": False}, "unsupported_map_axes"),
                   ({"xmin": float("nan")}, "invalid_map_bounds"),
                   ({"xmax": -8.6}, "invalid_map_bounds"),
                   ({"pixels_per_metre": 999}, "inconsistent_map_scale"),
                   ({"plot_rect": [0, 0, 10000, 720]}, "invalid_map_layout")]
        for changed, code in changes:
            with self.subTest(changed=changed):
                metadata = copy.deepcopy(self.metadata)
                metadata["views"]["overview"].update(changed)
                with self.assertRaises(GoalOverlayUnavailable) as caught:
                    self.render(metadata=metadata)
                self.assertEqual(caught.exception.code, code)

    def test_bad_target_coordinates_and_corrupted_image_fail_explicitly(self):
        for bad in [{"x": float("nan"), "y": 0}, {"x": True, "y": 0}, {"x": 1.7e308, "y": 0}, {}]:
            with self.subTest(bad=bad), self.assertRaises(GoalOverlayUnavailable) as caught:
                self.render(arguments=bad)
            self.assertEqual(caught.exception.code, "invalid_goal_coordinates")
        with self.assertRaises(GoalOverlayUnavailable) as caught:
            self.render(image=b'not png')
        self.assertEqual(caught.exception.code, "invalid_map_image")

    def test_snapshot_active_is_distinct_from_the_new_accepted_goal(self):
        active = {"goal_id": "old-goal", "map_session_id": "map-one", "x": -2.0, "y": 0.0,
                  "actual_endpoint": {"x": -1.5, "y": 0.0}, "status": "superseded"}
        output, details = self.render(snapshot_active=active)
        self.assertEqual(details["snapshot_active"]["goal_id"], "old-goal")
        self.assertEqual(details["snapshot_active"]["x"], -1.5)
        self.assertIsNone(details["adjusted_endpoint"], 'an old goal endpoint became the new target endpoint')
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.getpixel((415, 335)), SNAPSHOT_ACTIVE)
            self.assertEqual(image.getpixel((590, 185)), MODEL_TARGET)
        self.assertTrue(any("取图时执行目标" in line for line in details["legend_lines"]))

    def test_old_session_active_target_is_omitted_with_a_warning(self):
        _, details = self.render(snapshot_active={"goal_id": "old", "map_session_id": "wrong", "x": 0, "y": 1})
        self.assertIsNone(details["snapshot_active"])
        self.assertTrue(details["warnings"])

    def test_only_matching_goal_has_an_adjusted_endpoint_annotation(self):
        active = {"goal_id": "new-goal", "map_session_id": "map-one", "x": 2, "y": 3,
                  "actual_endpoint": {"x": 2.5, "y": 3.0}, "status": "tracking"}
        _, details = self.render(snapshot_active=active)
        self.assertEqual(details["adjusted_endpoint"], {"x": 2.5, "y": 3.0})
        _, details = self.render(receipt={**self.receipt, "goal_id": "", "actual_endpoint": {"x": 2.5, "y": 3}})
        self.assertIsNone(details["adjusted_endpoint"])

    def test_rejection_and_unknown_receipt_never_claim_execution(self):
        for receipt, status, phrase in [({**self.receipt, "accepted": False}, "rejected", "未接受"),
                                        ({"map_session_id": "map-one"}, "unknown", "接收结果未知")]:
            _, details = self.render(receipt=receipt)
            self.assertEqual(details["status"], status)
            self.assertTrue(any(phrase in line for line in details["legend_lines"]))

    def test_pose_missing_omits_intention_line_without_fabricating_origin(self):
        metadata = copy.deepcopy(self.metadata)
        del metadata["pose"]
        metadata["start"] = {"x": 7.0, "y": 4.0, "yaw": 1.0}
        _, details = self.render(metadata=metadata)
        self.assertFalse(details["intent_line_drawn"])
        self.assertFalse(details["decision_start"]["available"])
        self.assertIsNone(details["decision_start"]["pixel"])
        self.assertEqual(details["intention_line"]["points_map"], [])
        self.assertTrue(any("缺少有效机器人位姿" in line for line in details["warnings"]))

    def test_start_marker_uses_current_snapshot_pose_not_map_session_origin(self):
        metadata = copy.deepcopy(self.metadata)
        metadata["start"] = {"x": 7.0, "y": 4.0, "yaw": 2.0}
        metadata["pose"] = {"x": -2.0, "y": 1.0, "yaw": -0.7}
        output, details = self.render(metadata=metadata)
        start = details["decision_start"]
        self.assertTrue(start["available"])
        self.assertTrue(start["visible"])
        self.assertEqual((start["x"], start["y"], start["yaw"]), (-2.0, 1.0, -0.7))
        self.assertEqual(start["source"], "snapshot.pose")
        self.assertEqual(start["source_snapshot_id"], metadata["snapshot_id"])
        self.assertEqual(start["map_session_id"], metadata["map_session_id"])
        # map +X projects right; map +Y projects up on the unchanged image.
        self.assertEqual(start["pixel"], [390.0, 285.0])
        self.assertEqual(details["intention_line"]["points_map"], [[-2.0, 1.0], [2.0, 3.0]])
        self.assertEqual(details["intention_line"]["points_pixel"], [[390.0, 285.0], [590.0, 185.0]])
        self.assertTrue(details["intention_line"]["drawn"])
        self.assertFalse(details["intention_line"]["is_planned_path"])
        self.assertFalse(details["intention_line"]["is_executed_path"])
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.getpixel((390, 285)), SNAPSHOT_START)
            self.assertEqual(image.getpixel((590, 185)), MODEL_TARGET)
        self.assertTrue(any("蓝色 START" in line for line in details["legend_lines"]))

    def test_start_preserves_independent_pose_and_map_layer_timestamps(self):
        metadata = copy.deepcopy(self.metadata)
        observed = metadata["observation_stamp_ns"]
        metadata["pose_stamp_ns"] = observed + 700_000_000
        metadata["source_stamps_ns"] = {"/esdf_map": observed, "/dynamic_obstacles": observed + 500_000_000}
        original = copy.deepcopy(metadata)
        _, details = self.render(metadata=metadata)
        start = details["decision_start"]
        self.assertEqual(start["pose_stamp_ns"], observed + 700_000_000)
        self.assertEqual(start["observation_stamp_ns"], observed)
        self.assertEqual(start["source_stamps_ns"], metadata["source_stamps_ns"])
        self.assertEqual(start["pose_to_observation_delta_ns"], 700_000_000)
        start["source_stamps_ns"]["/esdf_map"] = 1
        self.assertEqual(metadata, original)
        self.assertTrue(any("不代表同步采样" in line for line in details["legend_lines"]))

    def test_unknown_or_invalid_pose_time_is_never_filled_from_image_time(self):
        for value in (None, 0, -1, True, "1700000000"):
            metadata = copy.deepcopy(self.metadata)
            metadata["pose_stamp_ns"] = value
            with self.subTest(value=value):
                start = snapshot_start(metadata)
                self.assertTrue(start["available"])
                self.assertIsNone(start["pose_stamp_ns"])
                self.assertIsNone(start["pose_to_observation_delta_ns"])
                self.assertEqual(start["observation_stamp_ns"], self.metadata["observation_stamp_ns"])
        _, details = self.render()
        self.assertTrue(any("时间戳未提供" in line for line in details["warnings"]))

    def test_invalid_snapshot_pose_never_falls_back_to_historical_start(self):
        metadata = copy.deepcopy(self.metadata)
        metadata["pose"] = {"x": float("nan"), "y": 0, "yaw": 0}
        metadata["start"] = {"x": 0, "y": 0, "yaw": 0}
        output, details = self.render(metadata=metadata)
        self.assertFalse(details["decision_start"]["available"])
        self.assertEqual(details["decision_start"]["reason"], "snapshot_pose_missing_or_invalid")
        self.assertFalse(details["intention_line"]["drawn"])
        self.assertEqual(details["intention_line"]["points_pixel"], [])
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.getpixel((490, 335)), (45, 51, 59))

    def test_offscreen_start_clips_the_line_without_rescaling_or_moving_origin(self):
        metadata = copy.deepcopy(self.metadata)
        metadata["pose"] = {"x": -20, "y": 0, "yaw": 0}
        output, details = self.render(metadata=metadata)
        self.assertTrue(details["decision_start"]["available"])
        self.assertFalse(details["decision_start"]["visible"])
        self.assertEqual(details["decision_start"]["pixel"], [-510.0, 335.0])
        self.assertTrue(details["intention_line"]["drawn"])
        self.assertEqual(details["source_image_size"], [960, 720])
        self.assertEqual(details["bounds"], {"xmin": -8.6, "xmax": 8.6, "ymin": -5.4, "ymax": 5.4})
        self.assertEqual((details["scale_x"], details["scale_y"]), (50.0, 50.0))
        self.assertTrue(any("起点位于原图范围外" in line for line in details["warnings"]))
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.width, 960)
            self.assertEqual(image.getpixel((10, 335)), (45, 51, 59))

    def test_coincident_start_and_target_records_both_without_claiming_a_drawn_line(self):
        output, details = self.render(arguments={"x": 0, "y": 0})
        self.assertEqual(details["decision_start"]["pixel"], details["target_pixel"])
        self.assertEqual(details["intention_line"]["points_map"], [[0.0, 0.0], [0.0, 0.0]])
        self.assertFalse(details["intent_line_drawn"])
        self.assertFalse(details["intention_line"]["drawn"])
        self.assertTrue(any("起点与目标重合" in line for line in details["legend_lines"]))
        with Image.open(io.BytesIO(output)) as image:
            self.assertEqual(image.getpixel((490, 335)), MODEL_TARGET)

    def test_start_and_line_leave_unannotated_basemap_pixels_identical(self):
        original = bytes(self.image)
        output, details = self.render()
        self.assertEqual(self.image, original)
        self.assertEqual(details["source_image_size"], [960, 720])
        with Image.open(io.BytesIO(original)) as before, Image.open(io.BytesIO(output)) as after:
            for rectangle in ((0, 0, 960, 50), (100, 500, 350, 600), (930, 100, 960, 600)):
                self.assertEqual(after.crop(rectangle).tobytes(), before.crop(rectangle).tobytes())

    def test_thin_markers_and_line_preserve_nearby_obstacles_and_have_no_black_labels(self):
        before = Image.new("RGB", (960, 720), (45, 51, 59))
        obstacle = (230, 81, 0)
        # Inside the small hollow start/target rings, beside the intention
        # segment, and under the old large target-label rectangle.
        preserved = [(492, 337), (588, 333), (520, 334), (520, 336), (615, 311)]
        for point in preserved:
            before.putpixel(point, obstacle)
        source = io.BytesIO()
        before.save(source, format="PNG")
        output, details = self.render(image=source.getvalue(), arguments={"x": 2., "y": 0.})
        self.assertTrue(details["intent_line_drawn"])
        with Image.open(io.BytesIO(output)) as after:
            for point in preserved:
                self.assertEqual(after.getpixel(point), obstacle, point)
            self.assertEqual(after.getpixel((490, 335)), SNAPSHOT_START)
            self.assertEqual(after.getpixel((590, 335)), MODEL_TARGET)
            self.assertEqual(after.getpixel((520, 335)), MODEL_TARGET)
            # All map changes are thin colored strokes; no opaque label box
            # or contrasting halo was painted over the source scene.
            changed = {new for old, new in zip(before.getdata(), after.crop((0, 0, 960, 720)).getdata())
                       if old != new}
            self.assertEqual(changed, {SNAPSHOT_START, MODEL_TARGET})

    def test_existing_robot_marker_and_heading_are_reused_without_repainting(self):
        before = Image.new("RGB", (960, 720), (45, 51, 59))
        draw = ImageDraw.Draw(before)
        draw.point((490, 335), fill=SNAPSHOT_START)
        draw.line(((494, 335), (503, 335)), fill=SNAPSHOT_START, width=1)
        draw.line(((499, 333), (503, 335), (499, 337)), fill=SNAPSHOT_START, width=1)
        source = io.BytesIO()
        before.save(source, format="PNG")
        metadata = copy.deepcopy(self.metadata)
        metadata["views"]["overview"]["robot_marker"] = {
            "drawn": True, "pixel": [490., 335.], "heading_drawn": True,
            "heading_tip_pixel": [503., 335.]}
        output, details = self.render(image=source.getvalue(), metadata=metadata,
                                      arguments={"x": 2., "y": 0.})
        self.assertEqual(details["decision_start"]["marker_label"], "ROBOT")
        self.assertEqual(details["decision_start"]["pixel"], [490., 335.])
        self.assertTrue(details["intent_line_drawn"])
        with Image.open(io.BytesIO(output)) as after:
            region = (485, 330, 504, 341)
            self.assertEqual(after.crop(region).tobytes(), before.crop(region).tobytes())


if __name__ == '__main__':
    unittest.main()
