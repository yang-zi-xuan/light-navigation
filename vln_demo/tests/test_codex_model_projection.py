"""Native model presentation stays small without changing archive/binding data."""
import base64
import copy
import json
import unittest

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.model_projection import compact_codex_result


def observation():
    legend = {"esdf": "distance field", "obstacles": "orange projection",
              "selection_guidance": "融合视觉细节、雷达空间信息和手机导航，亮色不证明可通行"}
    robot = {"u": 169.5, "v": 219.5, "yaw": .25}
    geometry = {
        "xmin": -14.95, "xmax": 29.95, "ymin": -24.95, "ymax": 24.95,
        "width": 450, "height": 500, "plot_rect": [0, 0, 449, 499],
        "pixels_per_metre": 10, "resolution_m": .1, "x_right": True, "y_up": True,
        "pixel_reference": "cell_center", "view_shape": "rectangle",
        "crop_applied": True, "resampling_applied": False,
        "source_geometry": {"width": 1500, "height": 1500, "xmin": -74.95},
        "source_grid_topic": "/esdf_map", "source_grid_stamp_ns": 100,
        "source_topics": ["/esdf_map", "/dynamic_obstacles"],
        "source_esdf_stamp_ns": 100, "source_obstacles_stamp_ns": 200,
        "grid_origin": {"x": -75, "y": -75}, "grid_bounds_m": {"xmin": -75},
        "obstacles_input_points": 20, "obstacles_nonfinite_points": 0,
        "obstacles_outside_grid": 0, "obstacles_drawn_cells": 15,
        "esdf_encoding": "distance_0_to_1m_as_91_to_1", "layers_synchronized": False,
        "legend": copy.deepcopy(legend), "robot_pixel": robot,
        "robot_marker": {
            "drawn": True, "label": "ROBOT", "heading_drawn": True,
            "position": {"x": 2, "y": 3}, "color": "#449cff", "pixel": [169.5, 219.5],
            "position_source": "navigation_state.pose", "is_obstacle": False,
            "pose_stamp_ns": 201, "yaw_rad": .25, "heading_tip_pixel": [196, 213],
        },
        "view_transform": {
            "mode": "uniform_border_crop", "source_size_px": [1500, 1500],
            "crop_rect_px": [600, 500, 1050, 1000],
            "crop_rect_convention": "left_top_inclusive_right_bottom_exclusive",
            "output_size_px": [450, 500], "scale_x": 1, "scale_y": 1,
            "source_resolution_m": .1, "resolution_m": .1,
            "background_rgb": [255, 255, 255], "removed_pixels_uniform": True,
            "removed_pixel_count": 2025000, "content_bbox_px": [660, 560, 990, 940],
            "reason": "uniform_margin_removed", "padding_m": 3, "min_window_m": 30,
            "robot_context_m": 5, "pixel_to_map": "x=xmin+u/pixels_per_metre",
            "pixel_to_source": "u_source=u+left",
        },
    }
    return {
        "source": "map_fused", "ok": True, "fresh": True, "navigation_state_ok": True,
        "ready": True, "health": {"map": True, "lio": True},
        "manual_latched": False, "operator_paused": False,
        "map_session_id": "map-one", "snapshot_id": "frame-one", "view": "fused",
        "observation_token": "native-frame-token", "image_indices": [0],
        "pose": {"x": 2, "y": 3, "yaw": .25}, "robot_pixel": robot,
        "pose_stamp_ns": 201, "observation_stamp_ns": 100,
        "geometry": geometry, "views": {"fused": copy.deepcopy(geometry)},
        "grid_bounds_m": {"xmin": -75}, "source_geometry": {"width": 1500},
        "source_topics": ["/esdf_map", "/dynamic_obstacles"], "source_grid_topic": "/esdf_map",
        "source_stamps_ns": {"/esdf_map": 100, "/dynamic_obstacles": 200},
        "source_ages_s": {"/esdf_map": 30, "/dynamic_obstacles": .1},
        "source_received_ages_s": {"/esdf_map": 29.9, "/dynamic_obstacles": .05},
        "source_skew_s": 29.9, "source_age_s": 30, "bridge_age_s": .02,
        "state_bridge_age_s": .02, "state_source_age_s": .03,
        "observation_ages": {"map": 30}, "freshness_basis": "live navigation and obstacles",
        "synchronized": False, "esdf_snapshot_reused": True,
        "layer_legend": legend,
        "waypoint_queue": {"intermediates": [{"id": "door", "x": 2, "y": 4}]},
        "active_goal": {"goal_id": "goal-one", "status": "tracking", "progress": .4},
    }


def status():
    """A healthy robot_status as the runtime returns it while a goal is tracked (taken from a real session)."""
    goal = {"goal_id": "ed428749fa26c9c0082d52f3c9cd78b9", "status": "tracking", "reason": "沿步道前方继续",
            "x": -43, "y": -122.5, "progress": 0.0773336}
    return {"ok": True, "backend": "lidar", "observation_token": "status-token", "future_field": "retain",
            "elapsed_ms": 65.42,
            "state": {
                "ok": True, "ready": True, "status": "tracking", "reason": "new_target", "fresh": True,
                "pose": {"x": -6.301010607849601, "y": -126.11492389218427, "yaw": 2.8650557690016236},
                "frame_id": "map", "units": "m", "map_session_id": "10daa3e9e5-6288c94b", "control_epoch": 54,
                "manual_latched": False, "remote_active": False, "operator_paused": False,
                "owner_id": "codex_6fad4e2901324f67bb7c4626ca50ebad",
                "bridge_age_s": 0.003203954000127851, "source_age_s": 1.04735673,
                "observation_stamp_ns": 1794322829023212432,
                "distances": {"travelled_m": 424.1327436067231, "goal_straight_line_m": 36.87659823182519,
                              "active_path_total_m": 37.20336349319672, "active_path_remaining_m": 37.126029893196716},
                "health": {"bridge": True, "odometry": True, "map": True, "lio": True},
                "waypoint_queue": {"active_id": "walk-north", "completed": False, "has_final": True,
                                   "final_goal": {"id": "walk-north", "status": "tracking", "x": -43, "y": -122.5,
                                                  "relative": {"bearing_deg": 13.98384786356306,
                                                               "distance_m": 36.898700725286524}},
                                   "intermediates": [], "relative_pose_stamp_ns": 1794322829823165893, "revision": 57},
                "planning_bounds_m": {"xmin": -53.2, "xmax": 46.8, "ymin": -174.60000000000002, "ymax": -74.6},
                "history": {"source": "/static_history_obstacles", "stamp_ns": 1794322827923039436, "active_columns": 0},
                "observation_ages": {"bridge_received_s": 0.04574176400001306, "lio_source_s": 0.627422836},
                "manual_step": None, "restored": False, "restore_pending": False, "restore_count": 0,
                "restored_from_session": None,
                "session_lineage": {"previous_session": "10daa3e9e5-6288c94a"},
                "deferred_writes": {"pending": 0, "expired": 0, "replayed": 0, "pending_ids": []},
                "lidar_available": True, "control": {"available": True, "age_s": 0.0, "manual_step": None},
                "active_goal": dict(goal), "last_goal": dict(goal), "future_state_field": "retain"}}


def result():
    return {"ok": True, "backend": "lidar", "observations": [observation()],
            "information_archive": {"status": "queued", "record_path": "/archive/frame.json",
                                    "images": [{"path": "/archive/map_fused.png"}]}}


class NativeModelProjectionTests(unittest.TestCase):
    def project(self, data=None):
        return compact_codex_result("robot_observe", result() if data is None else data)

    def test_keeps_current_native_geometry_and_token_with_identical_pixel_conversion(self):
        original = result()
        shown = self.project(original)["observations"][0]
        source = original["observations"][0]
        self.assertEqual(shown["observation_token"], source["observation_token"])
        self.assertEqual(shown["snapshot_id"], source["snapshot_id"])
        self.assertEqual(shown["map_session_id"], source["map_session_id"])
        fields = ("xmin", "xmax", "ymin", "ymax", "width", "height", "plot_rect",
                  "pixels_per_metre", "resolution_m", "x_right", "y_up", "pixel_reference",
                  "crop_applied", "resampling_applied", "view_shape")
        for key in fields:
            self.assertEqual(shown["geometry"][key], source["geometry"][key], key)
        original_binding = {"view": "fused", "snapshot_id": "frame-one", "geometry": source["geometry"]}
        shown_binding = {**original_binding, "geometry": shown["geometry"]}
        for pixel in ((0, 0), (449, 499), (169.5, 219.5)):
            self.assertEqual(RobotRuntime.pixel(shown_binding, *pixel),
                             RobotRuntime.pixel(original_binding, *pixel))

    def test_removes_known_diagnostics_and_preserves_one_legend_and_robot_pixel(self):
        shown = self.project()["observations"][0]
        for key in ("views", "source_geometry", "grid_bounds_m", "source_topics", "source_stamps_ns",
                    "source_received_ages_s", "source_skew_s", "state_bridge_age_s", "state_source_age_s",
                    "source_age_s", "bridge_age_s", "observation_ages", "freshness_basis"):
            self.assertNotIn(key, shown)
        for key in ("source_geometry", "grid_bounds_m", "grid_origin", "source_grid_topic",
                    "source_grid_stamp_ns", "source_topics", "source_esdf_stamp_ns",
                    "source_obstacles_stamp_ns", "obstacles_input_points", "obstacles_nonfinite_points",
                    "obstacles_outside_grid", "obstacles_drawn_cells", "esdf_encoding",
                    "layers_synchronized", "legend", "robot_pixel"):
            self.assertNotIn(key, shown["geometry"])
        self.assertEqual(shown["layer_legend"], observation()["layer_legend"])
        self.assertEqual(shown["robot_pixel"], observation()["robot_pixel"])

    def test_keeps_layer_ages_pose_times_stopping_state_and_active_progress(self):
        shown = self.project()["observations"][0]
        original = observation()
        for key in ("ok", "fresh", "navigation_state_ok", "ready", "health", "manual_latched",
                    "operator_paused", "pose", "pose_stamp_ns", "observation_stamp_ns",
                    "source_ages_s", "synchronized", "esdf_snapshot_reused", "waypoint_queue", "active_goal"):
            self.assertEqual(shown[key], original[key], key)

    def test_keeps_minimal_transform_and_drawn_marker(self):
        shown = self.project()["observations"][0]["geometry"]
        original = observation()["geometry"]
        for key in ("mode", "source_size_px", "crop_rect_px", "crop_rect_convention",
                    "output_size_px", "scale_x", "scale_y", "reason"):
            self.assertEqual(shown["view_transform"][key], original["view_transform"][key], key)
        for key in ("content_bbox_px", "padding_m", "min_window_m", "robot_context_m", "pixel_to_map"):
            self.assertNotIn(key, shown["view_transform"])
        self.assertEqual(shown["robot_marker"], {"drawn": True, "label": "ROBOT", "heading_drawn": True})

    def test_does_not_mutate_raw_data_bindings_images_or_archive_paths(self):
        original = result()
        original["raw_image"] = {"data": base64.b64encode(b"unchanged PNG bytes").decode("ascii")}
        before = copy.deepcopy(original)
        shown = self.project(original)
        self.assertEqual(original, before)
        self.assertEqual(shown["raw_image"], before["raw_image"])
        self.assertEqual(shown["information_archive"], before["information_archive"])
        self.assertEqual(base64.b64decode(shown["raw_image"]["data"]), b"unchanged PNG bytes")
        shown["observations"][0]["geometry"]["plot_rect"][0] = 99
        shown["information_archive"]["images"][0]["path"] = "/changed.png"
        self.assertEqual(original, before, "presentation cannot modify raw records or token geometry")

    def test_unknown_business_fields_survive_at_each_kept_level(self):
        original = result()
        original["new_result_field"] = {"value": [1, 2]}
        seen = original["observations"][0]
        seen["new_observation_field"] = {"note": "retain"}
        seen["geometry"]["new_sensor_warning"] = "uncalibrated"
        seen["geometry"]["source_new_warning"] = "retain source-prefixed unknown fields"
        seen["geometry"]["view_transform"]["new_transform_warning"] = "retain"
        seen["geometry"]["robot_marker"]["new_marker_quality"] = "approximate"
        shown = self.project(original)
        self.assertEqual(shown["new_result_field"], original["new_result_field"])
        projected = shown["observations"][0]
        self.assertEqual(projected["new_observation_field"], seen["new_observation_field"])
        self.assertEqual(projected["geometry"]["new_sensor_warning"], "uncalibrated")
        self.assertIn("source_new_warning", projected["geometry"])
        self.assertIn("new_transform_warning", projected["geometry"]["view_transform"])
        self.assertIn("new_marker_quality", projected["geometry"]["robot_marker"])

    def test_unknown_fields_inside_coordinate_copies_and_other_views_stay_visible(self):
        original = result()
        seen = original["observations"][0]
        seen["source_geometry"]["new_warning"] = "source calibration uncertain"
        seen["geometry"]["source_geometry"]["grid_origin"] = {"x": 0, "new_quality": "uncalibrated"}
        seen["views"]["future_view"] = {"new_warning": "different coordinate frame"}
        shown = self.project(original)["observations"][0]
        self.assertEqual(shown["source_geometry"], seen["source_geometry"])
        self.assertEqual(shown["geometry"]["source_geometry"], seen["geometry"]["source_geometry"])
        self.assertEqual(shown["views"], seen["views"])

    def test_missing_or_failed_robot_marker_retains_reason_and_entire_metadata(self):
        for marker in ({"drawn": False, "reason": "robot_pose_outside_image", "pixel": [500, -3],
                        "position": {"x": 50, "y": 10}, "heading_drawn": False},
                       {"reason": "marker_status_unknown", "position": {"x": 50, "y": 10}}):
            original = result()
            original["observations"][0]["geometry"]["robot_marker"] = marker
            shown = self.project(original)
            self.assertEqual(shown["observations"][0]["geometry"]["robot_marker"], marker)

    def test_drawn_marker_keeps_its_only_position_pixel_yaw_and_pose_timestamp(self):
        for missing in (("pose", "robot_pixel", "pose_stamp_ns"), ("pose",), ("robot_pixel",),
                        ("pose_stamp_ns",)):
            original = result()
            seen = original["observations"][0]
            for key in missing:
                seen.pop(key)
            shown = self.project(original)["observations"][0]["geometry"]["robot_marker"]
            marker = seen["geometry"]["robot_marker"]
            if "pose" in missing:
                self.assertEqual(shown["position"], marker["position"])
            if "robot_pixel" in missing:
                self.assertEqual(shown["pixel"], marker["pixel"])
            if "pose_stamp_ns" in missing:
                self.assertEqual(shown["pose_stamp_ns"], marker["pose_stamp_ns"])
            if "pose" in missing and "robot_pixel" in missing:
                self.assertEqual(shown["yaw_rad"], marker["yaw_rad"])

    def test_marker_values_that_differ_from_pose_and_pixel_are_not_called_duplicates(self):
        original = result()
        marker = original["observations"][0]["geometry"]["robot_marker"]
        marker.update(position={"x": 9, "y": 10}, pixel=[1, 2], yaw_rad=1.5, pose_stamp_ns=999,
                      color="unknown-color", position_source="new-source", is_obstacle=True)
        shown = self.project(original)["observations"][0]["geometry"]["robot_marker"]
        for key in ("position", "pixel", "yaw_rad", "pose_stamp_ns", "color", "position_source", "is_obstacle"):
            self.assertEqual(shown[key], marker[key], key)

    def test_geometry_specific_legend_warning_and_different_robot_pixel_are_not_dropped(self):
        original = result()
        geometry = original["observations"][0]["geometry"]
        geometry["legend"]["new_warning"] = "only in this view"
        geometry["robot_pixel"] = {"u": 1, "v": 2, "yaw": 3}
        shown = self.project(original)["observations"][0]["geometry"]
        self.assertEqual(shown["legend"], geometry["legend"])
        self.assertEqual(shown["robot_pixel"], geometry["robot_pixel"])

    def test_no_individual_layer_ages_does_not_remove_the_only_source_age(self):
        original = result()
        original["observations"][0].pop("source_ages_s")
        self.assertEqual(self.project(original)["observations"][0]["source_age_s"], 30)

    def test_geometry_only_in_views_or_source_table_is_preserved(self):
        for geometry in (None, "unknown format"):
            original = result()
            seen = original["observations"][0]
            seen["geometry"] = geometry
            shown = self.project(original)["observations"][0]
            for key in ("views", "source_geometry", "grid_bounds_m", "geometry"):
                self.assertEqual(shown[key], seen[key], key)

    def test_failed_stale_uncertain_and_invalid_nested_results_are_verbatim(self):
        mutations = [
            lambda data: data.update(ok=False),
            lambda data: data["observations"][0].update(ok=False),
            lambda data: data["observations"][0].update(fresh=False),
            lambda data: data["observations"][0].update(ready=False),
            lambda data: data["observations"][0].update(navigation_state_ok=False),
            lambda data: data["observations"][0].update(error="state stale"),
            lambda data: data["observations"][0].update(command_outcome_unknown=True),
            lambda data: data["observations"][0].update(transport_unknown=True),
            lambda data: data["observations"][0].update(outcome="unknown"),
            lambda data: data["observations"][0]["health"].update(map=False),
            lambda data: data["observations"][0].update(new_sensor_field={"valid": False}),
            lambda data: data["observations"][0].update(new_sensor_field={"ok": False}),
            lambda data: data["observations"][0]["geometry"]["robot_marker"].update(error="projection failed"),
            lambda data: data["information_archive"].update(status="error", error="write failed"),
        ]
        for mutate in mutations:
            original = result()
            mutate(original)
            with self.subTest(original=original):
                self.assertEqual(self.project(original), original)

    def test_other_sources_and_unknown_tools_remain_complete(self):
        for source in ("phone", "phone_hd", "route_map", "depth", "future_source"):
            original = result()
            original["observations"][0]["source"] = source
            self.assertEqual(self.project(original), original, source)
        original = result()
        for tool in ("observe_lidar", "future_tool", "robot_goal_pixel", "robot_append_final",
                     "robot_query", "robot_stop", "robot_move"):
            self.assertEqual(compact_codex_result(tool, original), original, tool)

    def test_mixed_successful_sources_only_compact_fused_picture(self):
        original = result()
        phone = {**copy.deepcopy(original["observations"][0]), "source": "phone"}
        original["observations"].append(phone)
        shown = self.project(original)
        self.assertNotIn("views", shown["observations"][0])
        self.assertEqual(shown["observations"][1], phone)

    def test_status_compaction_keeps_token_queue_critical_state_and_unknown_fields(self):
        original = {"ok": True, "backend": "lidar", "observation_token": "status-token",
                    "state": observation(), "sensors": {"phone": {"fresh": True, "age_ms": 20}},
                    "new_status_field": "retain"}
        before = copy.deepcopy(original)
        shown = compact_codex_result("robot_status", original)
        self.assertEqual(original, before)
        self.assertNotIn("views", shown["state"])
        self.assertEqual(shown["state"]["waypoint_queue"], original["state"]["waypoint_queue"])
        self.assertEqual(shown["state"]["health"], original["state"]["health"])
        for key in ("observation_token", "sensors", "new_status_field"):
            self.assertEqual(shown[key], original[key])
        original["state"]["health"]["lio"] = False
        self.assertEqual(compact_codex_result("robot_status", original), original)

    def test_status_without_a_selection_shows_position_queue_and_control_only(self):
        original = status()
        before = copy.deepcopy(original)
        shown = compact_codex_result("robot_status", original)
        self.assertEqual(original, before, "the archive copy is never edited")
        state = shown["state"]
        for key in ("ok", "ready", "status", "reason", "fresh", "pose", "map_session_id", "health", "lidar_available",
                    "waypoint_queue", "distances", "active_goal", "planning_bounds_m", "control", "manual_latched",
                    "remote_active", "operator_paused", "manual_step", "future_state_field"):
            self.assertIn(key, state)
        for key in ("observation_ages", "bridge_age_s", "source_age_s", "observation_stamp_ns", "history",
                    "session_lineage", "deferred_writes", "restore_count", "owner_id", "control_epoch", "frame_id",
                    "units"):
            self.assertNotIn(key, state, key + " is a diagnostic")
        self.assertEqual((shown["observation_token"], shown["future_field"]), ("status-token", "retain"))
        self.assertNotIn("sensors", shown, "sensor health is read only when asked for")
        self.assertNotIn("last_goal", state, "the same goal is not repeated")
        self.assertLess(len(json.dumps(shown)), .7 * len(json.dumps(original)))

    def test_status_numbers_are_rounded_to_the_millimetre(self):
        shown = compact_codex_result("robot_status", status())
        self.assertEqual(shown["state"]["pose"], {"x": -6.301, "y": -126.115, "yaw": 2.865})
        self.assertEqual(shown["state"]["distances"]["active_path_remaining_m"], 37.126)
        self.assertEqual(shown["state"]["waypoint_queue"]["relative_pose_stamp_ns"], 1794322829823165893)

    def test_status_shows_exactly_the_selected_parts(self):
        keys = {"pose": "pose", "queue": "waypoint_queue", "control": "control", "diagnostics": "observation_ages"}
        for sections in (["pose"], ["queue"], ["control"], ["diagnostics"], ["pose", "control"]):
            shown = compact_codex_result("robot_status", {**status(), "sections": sections})
            for name, key in keys.items():
                self.assertEqual(key in shown["state"], name in sections, (sections, key))
            self.assertNotIn("sections", shown)
            # Never selected away: what the reply is, the binding token, and fields this table does not know.
            for key in ("ok", "status", "reason", "fresh", "future_state_field"):
                self.assertIn(key, shown["state"], (sections, key))
            self.assertEqual((shown["ok"], shown["observation_token"], shown["future_field"]),
                             (True, "status-token", "retain"))
        diagnostics = compact_codex_result("robot_status", {**status(), "sections": ["diagnostics"]})["state"]
        for key in ("bridge_age_s", "history", "session_lineage", "owner_id", "control_epoch"):
            self.assertIn(key, diagnostics)

    def test_a_status_with_a_problem_is_returned_whole_whatever_was_selected(self):
        for change in (lambda s: s["health"].update(lio=False), lambda s: s.update(fresh=False),
                       lambda s: s["control"].update(available=False), lambda s: s.update(ok=False, error="stale")):
            original = {**status(), "sections": ["queue"]}
            change(original["state"])
            self.assertEqual(compact_codex_result("robot_status", copy.deepcopy(original)), original)
        changed = {**status(), "sections": ["queue"], "controller_changed": {"running": "official"}}
        self.assertEqual(compact_codex_result("robot_status", copy.deepcopy(changed)), changed)

    def test_facts_that_change_what_can_be_done_show_with_every_selection(self):
        cases = (({"restored": True, "restored_from_session": "map-zero"}, ("restored", "restored_from_session")),
                 ({"restore_pending": True}, ("restore_pending",)),
                 ({"manual_latched": True}, ("manual_latched",)),
                 ({"remote_active": True}, ("remote_active",)),
                 ({"operator_paused": True}, ("operator_paused",)),
                 ({"lidar_available": False, "lidar_reason": "localization_not_ready"},
                  ("lidar_available", "lidar_reason")),
                 ({"deferred_writes": {"pending": 1, "expired": 0, "replayed": 0, "pending_ids": ["stop-1"]}},
                  ("deferred_writes",)))
        for change, visible in cases:
            original = {**status(), "sections": ["diagnostics" if "manual_latched" in change else "queue"]}
            original["state"].update(change)
            shown = compact_codex_result("robot_status", original)["state"]
            for key in visible:
                self.assertEqual(shown[key], original["state"][key], key)
        quiet = compact_codex_result("robot_status", {**status(), "sections": ["queue"]})["state"]
        for key in ("restored", "manual_latched", "lidar_available", "deferred_writes"):
            self.assertNotIn(key, quiet)

    def test_the_arm_part_follows_the_selection_unless_the_arms_need_attention(self):
        arm = {"engaged": True, "state": "holding", "end_effector": "rubber_hand", "frame": "body",
               "left": {"x": 0.2654321, "y": 0.149, "z": 0.048}, "right": {"x": 0.262, "y": -0.151, "z": 0.046}}
        joints = {"unit": "rad", "measured": {"waist": [0.0, 0.0, 0.0], "left": [0.1] * 7, "right": [0.1] * 7}}
        default = compact_codex_result("robot_status", {**status(), "arm": arm})
        self.assertEqual(default["arm"]["left"], {"x": 0.265, "y": 0.149, "z": 0.048})
        self.assertNotIn("arm_joints", default)
        self.assertNotIn("arm", compact_codex_result("robot_status", {**status(), "arm": arm, "sections": ["pose"]}))
        selected = compact_codex_result("robot_status",
                                        {**status(), "arm": arm, "arm_joints": joints, "sections": ["arm_joints"]})
        self.assertEqual(selected["arm_joints"], joints)
        self.assertNotIn("arm", selected)
        self.assertNotIn("pose", selected["state"])
        for notable in ({"fault": "tracking_error"}, {"hold": "paused"}, {"controller_walking": False},
                        {"engaged": False, "state": "unavailable", "reason": "arm_outlet_unavailable"}):
            shown = compact_codex_result("robot_status", {**status(), "arm": {**arm, **notable}, "sections": ["pose"]})
            self.assertEqual(shown["arm"]["state"], {**arm, **notable}["state"], notable)

    def test_partial_controller_capability_survives_pose_only_status(self):
        for control in ({"controller": "official", "official": {"arm_sdk_available": False}},
                        {"controller": "official", "official": {"arm_velocity_inhibited": True}},
                        {"controller": "sonic", "arm_available": False},
                        {"controller": "sonic", "walking_available": False}):
            original = {**status(), "sections": ["pose"]}
            original["state"]["control"].update(control)
            shown = compact_codex_result("robot_status", original)
            self.assertEqual(shown["state"]["control"], original["state"]["control"])
            self.assertNotIn("history", shown["state"])
        arm = {"state": "idle", "engaged": False, "arm_sdk_available": False}
        self.assertEqual(compact_codex_result("robot_status", {**status(), "arm": arm,
                                                               "sections": ["pose"]})["arm"], arm)

    def test_terminal_motion_reason_visible_after_outlet_recovers(self):
        for branch, terminal in (("manual_step", "interrupted"), ("last_goal", "aborted"),
                                 ("active_goal", "rejected"), ("manual_step", "cancelled")):
            original = {**status(), "sections": ["pose"]}
            receipt = {"status": terminal, "reason": "direct_odometry_stale", "goal_id": "step1"}
            original["state"][branch] = receipt
            shown = compact_codex_result("robot_status", original)
            self.assertEqual(shown["state"][branch], receipt)
        original = {**status(), "sections": ["pose"]}
        original["state"]["control"]["manual_step"] = receipt
        self.assertEqual(compact_codex_result("robot_status", original)["state"]["control"]["manual_step"], receipt)

    def test_state_attached_to_an_observation_reads_like_a_status_without_a_selection(self):
        original = {**result(), "robot": status()}
        shown = self.project(original)
        self.assertIn("pose", shown["robot"]["state"])
        self.assertIn("waypoint_queue", shown["robot"]["state"])
        self.assertNotIn("history", shown["robot"]["state"])
        self.assertEqual(shown["robot"]["observation_token"], "status-token")
        original["robot"]["state"]["health"]["lio"] = False
        self.assertEqual(self.project(original), original)

    def test_unknown_or_missing_success_shape_is_not_reinterpreted(self):
        for original in ({"state": observation()}, {"ok": True, "state": {"status": "waiting"}},
                         [observation()], None, "unexpected"):
            self.assertEqual(compact_codex_result("robot_status", original), original)

    def test_realistic_json_has_less_repetition_without_a_size_based_truncation(self):
        original = result()
        original["observations"][0]["new_business_evidence"] = "evidence" * 1000
        shown = self.project(original)
        self.assertLess(len(json.dumps(shown)), len(json.dumps(original)))
        self.assertEqual(shown["observations"][0]["new_business_evidence"],
                         original["observations"][0]["new_business_evidence"])



class GeolocationExposureTests(unittest.TestCase):
    ROUTE = {"ok": True, "source": "route", "state": "navigating", "navigable": True, "fresh": True,
             "location": {"longitude": 116.1, "latitude": 39.1, "coordinate_system": "wgs84",
                          "accuracy_m": 35.0, "age_ms": 900, "provider": "gps", "is_mock": False},
             "map_location": {"longitude": 116.2, "latitude": 39.2, "coordinate_system": "gcj02"},
             "destination": {"longitude": 116.3, "latitude": 39.3, "coordinate_system": "gcj02", "name": "门口"},
             "coarse_location": {"status": "ready", "position": {"longitude": 1, "latitude": 2}},
             "effective_location_age_seconds": 1.2, "target_request_id": "t1",
             "navigation": {"instruction": "向前直行", "remaining_distance_m": 120.0, "distance_to_next_turn_m": 40.0,
                            "next_waypoint": {"longitude": 116.25, "latitude": 39.25, "coordinate_system": "gcj02"}}}
    VIEW = {"ok": True, "request_id": "v", "map_viewport": {
        "status": "applied", "request_id": "v", "zoom_level": 17, "anchor_source": "gps",
        "origin": {"longitude": 1, "latitude": 2, "coordinate_system": "gcj02"},
        "center": {"longitude": 1, "latitude": 2, "coordinate_system": "gcj02"},
        "bounds": {"west": 1, "south": 2, "east": 3, "north": 4}}}

    def test_positions_reach_the_model_by_default(self):
        observed = compact_codex_result("robot_observe", {"ok": True, "observations": [copy.deepcopy(self.ROUTE)]})
        route = observed["observations"][0]
        self.assertEqual(route["location"]["accuracy_m"], 35.0)
        self.assertEqual(route["map_location"]["coordinate_system"], "gcj02")
        self.assertIn("next_waypoint", route["navigation"])
        view = compact_codex_result("set_phone_navigation_view", copy.deepcopy(self.VIEW))
        self.assertIn("center", view["map_viewport"])

    def test_route_and_map_view_reach_the_model_without_any_geographic_position(self):
        import os
        from unittest.mock import patch
        with patch.dict(os.environ, {"LONGAN_MODEL_GEOLOCATION": "0"}):
            observed = compact_codex_result("robot_observe", {"ok": True, "observations": [copy.deepcopy(self.ROUTE)]})
            view = compact_codex_result("set_phone_navigation_view", copy.deepcopy(self.VIEW))
        route = observed["observations"][0]
        for key in ("location", "map_location", "destination", "coarse_location", "effective_location_age_seconds"):
            self.assertNotIn(key, route)
        self.assertNotIn("next_waypoint", route["navigation"])
        self.assertEqual(route["navigation"]["instruction"], "向前直行")
        self.assertEqual(route["navigation"]["distance_to_next_turn_m"], 40.0)
        self.assertEqual(route["target_request_id"], "t1")
        text = json.dumps(observed, ensure_ascii=False)
        for word in ("longitude", "latitude", "wgs84", "gcj02"):
            self.assertNotIn(word, text)
        self.assertEqual(view["map_viewport"], {"status": "applied", "request_id": "v", "zoom_level": 17})

    def test_failed_route_is_filtered_too_and_the_input_is_not_mutated(self):
        import os
        from unittest.mock import patch
        failed = {**copy.deepcopy(self.ROUTE), "ok": False, "error": "Phone navigation is stale", "navigation": None}
        original = copy.deepcopy(failed)
        with patch.dict(os.environ, {"LONGAN_MODEL_GEOLOCATION": "0"}):
            result = compact_codex_result("robot_observe", {"ok": False, "observations": [failed]})
        self.assertNotIn("location", result["observations"][0])
        self.assertEqual(failed, original)

    def test_target_receipt_and_lidar_status_are_untouched(self):
        receipt = {"ok": True, "destination": {"longitude": 116.3, "latitude": 39.3}, "status": "accepted"}
        self.assertEqual(compact_codex_result("set_phone_navigation_target", copy.deepcopy(receipt)), receipt)
        status = {"ok": False, "state": {"ok": False, "pose": {"x": 1, "y": 2, "yaw": 0}}}
        self.assertEqual(compact_codex_result("robot_status", copy.deepcopy(status)), status)


if __name__ == "__main__":
    unittest.main()
