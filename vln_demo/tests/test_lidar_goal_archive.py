"""Exact observed-fused-frame pairing and target geometry, with no robot commands."""
import base64
import copy
import io
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from PIL import Image

from agent_harness import lidar_goal_archive as module
from agent_harness.lidar_goal_archive import LidarGoalArchive
from agent_harness.lidar_goal_trace import MODEL_TARGET


def snapshot(stamp=110, session="map-one", target=None):
    output = io.BytesIO()
    image = Image.new("RGB", (505, 505), (45, 51, 59))
    image.putpixel((200, 201), (230, 81, 0))
    image.save(output, format="PNG")
    value = {"map_session_id": session, "snapshot_id": session + ":" + str(stamp),
             "rendered_stamp_ns": stamp, "observation_stamp_ns": 90, "frame_id": "map",
             "source_topics": ["/esdf_map", "/dynamic_obstacles"],
             "source_stamps_ns": {"/esdf_map": 80, "/dynamic_obstacles": 90},
             "source_ages_s": {"/esdf_map": 0.03, "/dynamic_obstacles": 0.02},
             "source_skew_s": 0.00000001,
             "layer_legend": {"esdf": "distance field", "obstacles": "#e65100"},
             "pose": {"x": 0, "y": 0, "yaw": 0},
             "pose_stamp_ns": 105,
             "images": {"fused": base64.b64encode(output.getvalue()).decode("ascii")},
             "views": {"fused": {"xmin": -25.2, "xmax": 25.2, "ymin": -25.2, "ymax": 25.2,
                                "pixels_per_metre": 10, "plot_rect": [0, 0, 504, 504]}}}
    if target:
        value["active_goal"] = target
    return value


def payload(command="wire-one", request="target_01", task="library_walk", operation=None):
    value = {"op": "set_lidar_goal", "goal_id": command, "owner_id": "owner-one", "x": 2, "y": 3,
             "reason": "advance toward the exit", "archive_context": {
                 "task_id": task, "request_id": request, "tool": "robot_goal",
                 "source_snapshot_id": "map-one:110"}}
    if operation:
        value.update(op="manage_lidar_queue_v2", request_id=value.pop("goal_id"), operation=operation,
                     waypoint_id="door", before_id="", clear_intermediates=False)
        value["archive_context"]["tool"] = {1: "robot_add_waypoint", 2: "robot_set_final", 5: "robot_append_final"}[operation]
    return value


def cropped_snapshot(stamp=110, session="map-one"):
    """Frozen same-frame crop/full pair with a simple exact pixel transform."""
    value = snapshot(stamp=stamp, session=session)
    value["images"]["fused_full"] = value["images"]["fused"]
    value["views"]["fused_full"] = copy.deepcopy(value["views"]["fused"])
    with Image.open(io.BytesIO(base64.b64decode(value["images"]["fused"]))) as image:
        output = io.BytesIO()
        image.crop((150, 150, 355, 355)).save(output, format="PNG")
    value["images"]["fused"] = base64.b64encode(output.getvalue()).decode("ascii")
    value["views"]["fused"].update(xmin=-10.2, xmax=10.2, ymin=-10.2, ymax=10.2,
                                  width=205, height=205, plot_rect=[0, 0, 204, 204],
                                  view_transform={"mode": "uniform_margin_crop", "source_size_px": [505, 505],
                                                  "crop_rect_px": [150, 150, 355, 355],
                                                  "scale_x": 1.0, "scale_y": 1.0,
                                                  "background_rgb": [45, 51, 59]})
    return value


class LidarGoalArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.archive = LidarGoalArchive(self.temp.name)
        self.addCleanup(self.temp.cleanup)
        self.addCleanup(self.archive.close)

    def enqueue(self, command=None, receipt=None, **kwargs):
        return self.archive.enqueue(command or payload(), receipt if receipt is not None else {"accepted": True, "ok": True},
                                    submitted_ns=kwargs.get("submitted_ns", 200),
                                    map_session_id=kwargs.get("map_session_id", "map-one"))

    def completed(self, command="wire-one"):
        until = time.monotonic() + 3
        while time.monotonic() < until:
            result = self.archive.lookup(command)
            if result and result["status"] != "queued":
                return result
            time.sleep(0.005)
        self.fail("archive worker did not finish")

    def record(self, result):
        return json.loads(Path(result["record_path"]).read_text())

    def test_exact_pre_submission_image_and_correct_marker_without_mutation(self):
        source, command = snapshot(), payload()
        receipt = {"accepted": True, "ok": True, "map_session_id": ""}
        original = copy.deepcopy((source, command, receipt))
        self.archive.update_snapshot(source)
        self.assertEqual(self.enqueue(command, receipt)["status"], "queued")
        result = self.completed()
        self.assertEqual(result["status"], "saved")
        record = self.record(result)
        self.assertEqual(record["receipt"], receipt)
        self.assertEqual(record["source_snapshot_id"], source["snapshot_id"])
        self.assertLess(record["snapshot"]["rendered_stamp_ns"], record["submitted_ns"])
        self.assertEqual(record["snapshot"]["view"], "fused")
        self.assertEqual(record["version"], 4)
        self.assertEqual(record["decision_start"]["source_snapshot_id"], source["snapshot_id"])
        self.assertEqual(record["decision_start"]["pose_stamp_ns"], 105)
        self.assertEqual(record["decision_start"]["pixel"], [252, 252])
        self.assertEqual(record["decision_start"], record["overlay"]["decision_start"])
        for key in ("source_topics", "source_stamps_ns", "source_ages_s", "source_skew_s", "layer_legend"):
            self.assertEqual(record["snapshot"][key], source[key])
        self.assertEqual(record["overlay"]["source_image_size"], [505, 505])
        for value, expected in zip(record["overlay"]["target_pixel"], [272, 222]):
            self.assertAlmostEqual(value, expected)
        self.assertNotIn("images", record["snapshot"])
        self.assertEqual(Path(result["source_image_path"]).read_bytes(), base64.b64decode(source["images"]["fused"]))
        with Image.open(result["image_path"]) as image:
            self.assertEqual(image.getpixel((272, 222)), MODEL_TARGET)
        self.assertEqual((source, command, receipt), original)

    def test_newer_grid_cannot_replace_the_observed_frame(self):
        source = snapshot()
        source["pose"] = {"x": -4, "y": 1, "yaw": 0.3}
        source["start"] = {"x": 20, "y": -8, "yaw": -2}
        self.archive.update_snapshot(source)
        newer = snapshot(stamp=900)
        newer["pose"] = {"x": 8, "y": 9, "yaw": 1.2}
        newer["pose_stamp_ns"] = 895
        self.archive.update_snapshot(newer)
        self.enqueue()
        result = self.completed()
        self.assertEqual(self.record(result)["snapshot"]["snapshot_id"], source["snapshot_id"])
        start = self.record(result)["decision_start"]
        self.assertEqual((start["x"], start["y"], start["pose_stamp_ns"]), (-4, 1, 105))

    def test_cropped_model_image_and_full_source_are_both_exact_and_target_uses_crop(self):
        source = cropped_snapshot()
        self.archive.update_snapshot(source)
        self.enqueue()
        result = self.completed()
        self.assertEqual(result["status"], "saved")
        self.assertEqual(Path(result["source_image_path"]).read_bytes(), base64.b64decode(source["images"]["fused"]))
        self.assertEqual(Path(result["full_source_image_path"]).read_bytes(), base64.b64decode(source["images"]["fused_full"]))
        record = self.record(result)
        self.assertEqual(record["snapshot"]["views"], source["views"])
        self.assertEqual(record["full_source_image"]["geometry"], source["views"]["fused_full"])
        self.assertEqual(record["full_source_image"]["status"], "saved")
        self.assertAlmostEqual(record["overlay"]["target_pixel"][0], 122)
        self.assertAlmostEqual(record["overlay"]["target_pixel"][1], 72)
        self.assertAlmostEqual(record["decision_start"]["pixel"][0], 102)
        with Image.open(result["image_path"]) as image:
            self.assertEqual(image.getpixel((122, 72)), MODEL_TARGET)

    def test_new_crop_missing_full_is_partial_but_keeps_model_image_and_overlay(self):
        source = cropped_snapshot()
        source["images"].pop("fused_full")
        self.archive.update_snapshot(source)
        self.enqueue()
        result = self.completed()
        self.assertEqual((result["status"], result["error"]), ("partial", "full_source_image_unavailable"))
        self.assertTrue(Path(result["source_image_path"]).is_file())
        self.assertTrue(Path(result["image_path"]).is_file())
        self.assertFalse(Path(result["full_source_image_path"]).exists())
        self.assertEqual(self.record(result)["full_source_image"]["status"], "error")

    def test_full_source_lookup_verifies_identity_bytes_and_compact_geometry_without_mutation(self):
        source = cropped_snapshot()
        self.archive.update_snapshot(source)
        compact = {"xmin": -10.2, "view_transform": {"scale_x": 1.0, "crop_rect_px": [150, 150, 355, 355]}}
        full = self.archive.snapshot_full_image(source["snapshot_id"], "map-one",
                                                model_image=source["images"]["fused"], model_geometry=compact)
        self.assertEqual(full["status"], "available")
        full["geometry"]["xmin"] = 999
        full["view_geometry"]["view_transform"]["background_rgb"][0] = 0
        self.assertEqual(source["views"]["fused_full"]["xmin"], -25.2)
        self.assertEqual(source["views"]["fused"]["view_transform"]["background_rgb"], [45, 51, 59])
        for arguments, expected in [
                ({"map_session_id": "other"}, "full_source_map_session_mismatch"),
                ({"model_image": "wrong"}, "full_source_model_image_mismatch"),
                ({"model_geometry": {"xmin": 123}}, "full_source_geometry_mismatch")]:
            kwargs = {"map_session_id": "map-one", **arguments}
            result = self.archive.snapshot_full_image(source["snapshot_id"], **kwargs)
            self.assertEqual(result["error"], expected)

    def test_full_source_cache_expiry_never_substitutes_a_newer_frame(self):
        source = cropped_snapshot()
        self.archive.update_snapshot(source)
        for stamp in range(1000, 1129):
            self.archive.update_snapshot(cropped_snapshot(stamp=stamp))
        result = self.archive.snapshot_full_image(source["snapshot_id"], "map-one")
        self.assertEqual((result["status"], result["error"]), ("error", "full_source_snapshot_unavailable"))
        self.assertNotIn("data", result)

    def test_missing_identity_or_evicted_frame_never_falls_back(self):
        self.archive.update_snapshot(snapshot(stamp=900))
        for index, identifier in enumerate((None, "map-one:110", [])):
            command = payload(command="missing-" + str(index))
            command["archive_context"]["source_snapshot_id"] = identifier
            self.enqueue(command)
            result = self.completed(command["goal_id"])
            self.assertEqual(result["status"], "missing")
            self.assertEqual(result["error"], "source_snapshot_unavailable" if index == 1 else "missing_source_snapshot")
            self.assertFalse(Path(result["image_path"]).exists())
            self.assertNotIn("snapshot", self.record(result))

    def test_frame_from_a_different_map_is_never_used(self):
        source = snapshot(session="another-map")
        self.archive.update_snapshot(source)
        command = payload()
        command["archive_context"]["source_snapshot_id"] = source["snapshot_id"]
        self.enqueue(command)
        self.assertEqual(self.completed()["error"], "map_session_changed")

    def test_missing_map_identity_is_recorded_without_guessing(self):
        self.archive.update_snapshot(snapshot())
        self.enqueue(map_session_id="")
        result = self.completed()
        self.assertEqual(result["error"], "missing_map_session")
        self.assertEqual(self.record(result)["map_session_id"], "")

    def test_rejected_and_unknown_results_keep_original_receipts(self):
        self.archive.update_snapshot(snapshot())
        for index, receipt in enumerate(({"accepted": False, "ok": False, "error": "manual_takeover"},
                                         {"ok": False, "error": "navigation_service_timeout"})):
            wire = "wire-" + str(index)
            self.enqueue(payload(command=wire), receipt)
            result = self.completed(wire)
            self.assertEqual(result["status"], "saved")
            record = self.record(result)
            self.assertEqual(record["receipt"], receipt)
            self.assertEqual(record["overlay"]["status"], "rejected" if index == 0 else "unknown")

    def test_intermediate_and_final_preserve_queue_and_group_across_owners(self):
        self.archive.update_snapshot(snapshot())
        results = []
        for operation in (1, 2, 5):
            wire = "queue-" + str(operation)
            command = payload(command=wire, operation=operation)
            command["owner_id"] = "owner-" + str(operation)
            receipt = {"accepted": True, "waypoint_queue": {"revision": operation, "intermediates": [{"id": "door"}]}}
            self.enqueue(command, receipt)
            result = self.completed(wire)
            self.assertEqual(result["status"], "saved")
            results.append(result)
            record = self.record(result)
            self.assertEqual(record["kind"], "intermediate" if operation == 1 else "final")
            self.assertEqual(record["target"]["waypoint_id"], "door")
            self.assertFalse(record["target"]["clear_intermediates"])
            self.assertEqual(record["receipt"]["waypoint_queue"], receipt["waypoint_queue"])
        self.assertEqual(results[0]["directory"], results[1]["directory"])

    def test_identical_wire_command_has_one_record(self):
        self.archive.update_snapshot(snapshot())
        first = self.enqueue()
        second = self.enqueue()
        self.assertEqual(first["record_path"], second["record_path"])
        result = self.completed()
        self.assertEqual(self.enqueue(), result)
        self.assertEqual(len(list(Path(self.temp.name).rglob("*.json"))), 1)

    def test_task_and_request_names_cannot_escape_root(self):
        self.archive.update_snapshot(snapshot())
        self.enqueue(payload(task="../../任务/../outside", request="../../request"))
        result = self.completed()
        self.assertEqual(result["status"], "saved")
        directory = Path(result["directory"])
        self.assertEqual(directory.name, "决策")
        self.assertEqual(directory.parent.parent, Path(self.temp.name))
        self.assertEqual(Path(result["image_path"]).parent, directory)

    def test_outside_target_uses_grid_edge_marker_without_expanding_map(self):
        command = payload()
        command["x"] = 40
        self.archive.update_snapshot(snapshot())
        self.enqueue(command)
        result = self.completed()
        self.assertEqual(result["status"], "saved")
        overlay = self.record(result)["overlay"]
        self.assertEqual(overlay["view"], "fused")
        self.assertFalse(overlay["target_visible"])
        self.assertEqual(overlay["source_image_size"], [505, 505])
        self.assertLessEqual(overlay["marker_pixel"][0], 504)
        self.assertGreater(overlay["target_pixel"][0], 504)

    def test_outside_crop_and_outside_full_source_keep_coordinates_and_exact_source_images(self):
        source = cropped_snapshot()
        original = copy.deepcopy(source)
        self.archive.update_snapshot(source)
        for index, (x, y, in_full) in enumerate([
                (20., 0., True), (40., 0., False), (25.2, 25.2, True),
                (-25.2, -25.2, True), (-40., 40., False), (1e9, -1e9, False)]):
            with self.subTest(x=x, y=y):
                wire = "outside-" + str(index)
                command = payload(command=wire, operation=1 if index % 2 else 5)
                command.update(x=x, y=y)
                self.enqueue(command)
                result = self.completed(wire)
                self.assertEqual(result["status"], "saved", result)
                record = self.record(result)
                overlay = record["overlay"]
                self.assertEqual(record["target"]["x"], x)
                self.assertEqual(record["target"]["y"], y)
                self.assertEqual(overlay["requested"], {"x": x, "y": y})
                self.assertTrue(overlay["target_outside_view"])
                self.assertEqual(overlay["target_in_full_source"], in_full)
                self.assertEqual(overlay["full_source_geometry_basis"], "views.fused_full")
                self.assertTrue(overlay["marker_is_direction_only"])
                self.assertTrue(overlay["accepted_is_not_arrival"])
                self.assertFalse(overlay["intention_line"]["is_planned_path"])
                self.assertEqual(overlay["intention_line"]["points_map"], [[0., 0.], [x, y]])
                self.assertEqual(overlay["source_image_size"], [205, 205])
                self.assertEqual(overlay["bounds"], {"xmin": -10.2, "xmax": 10.2,
                                                    "ymin": -10.2, "ymax": 10.2})
                self.assertAlmostEqual(overlay["target_pixel"][0], (x+10.2)*10, delta=1e-5)
                self.assertAlmostEqual(overlay["target_pixel"][1], (10.2-y)*10, delta=1e-5)
                self.assertAlmostEqual(overlay["target_full_source_pixel"][0], (x+25.2)*10, delta=1e-5)
                self.assertAlmostEqual(overlay["target_full_source_pixel"][1], (25.2-y)*10, delta=1e-5)
                self.assertTrue(all(0 <= value <= 204 for value in overlay["marker_pixel"]))
                self.assertEqual(Path(result["source_image_path"]).read_bytes(),
                                 base64.b64decode(source["images"]["fused"]))
                self.assertEqual(Path(result["full_source_image_path"]).read_bytes(),
                                 base64.b64decode(source["images"]["fused_full"]))
                self.assertEqual(record["snapshot"]["views"], source["views"])
                with Image.open(result["image_path"]) as image:
                    self.assertEqual(image.width, 205)
                    self.assertGreater(image.height, 205)
        self.assertEqual(source, original)

    def test_full_source_classification_can_use_embedded_geometry_without_a_full_view(self):
        source = cropped_snapshot()
        source["views"]["fused"]["source_geometry"] = source["views"].pop("fused_full")
        self.archive.update_snapshot(source)
        command = payload()
        command.update(x=20., y=0.)
        self.enqueue(command)
        result = self.completed()
        # The full image is missing its separate view contract, so archival
        # status is partial; the known source projection can still be stated.
        self.assertEqual(result["status"], "partial")
        overlay = self.record(result)["overlay"]
        self.assertTrue(overlay["target_outside_view"])
        self.assertTrue(overlay["target_in_full_source"])
        self.assertEqual(overlay["full_source_geometry_basis"], "views.fused.source_geometry")

    def test_target_on_model_view_boundary_uses_its_actual_pixel(self):
        source = cropped_snapshot()
        self.archive.update_snapshot(source)
        command = payload()
        command.update(x=10.2, y=-10.2)
        self.enqueue(command)
        result = self.completed()
        self.assertEqual(result["status"], "saved")
        overlay = self.record(result)["overlay"]
        self.assertTrue(overlay["target_visible"])
        self.assertFalse(overlay["target_outside_view"])
        self.assertFalse(overlay["marker_is_direction_only"])
        self.assertTrue(overlay["target_in_full_source"])
        self.assertEqual(overlay["target_pixel"], [204., 204.])
        self.assertEqual(overlay["marker_pixel"], overlay["target_pixel"])

    def test_malformed_full_projection_is_unknown_without_losing_outside_target(self):
        source = cropped_snapshot()
        source["views"]["fused_full"]["y_up"] = False
        self.archive.update_snapshot(source)
        command = payload()
        command.update(x=20., y=0.)
        self.enqueue(command)
        result = self.completed()
        self.assertEqual(result["status"], "saved")
        overlay = self.record(result)["overlay"]
        self.assertIsNone(overlay["target_in_full_source"])
        self.assertIsNone(overlay["target_full_source_pixel"])
        self.assertEqual(overlay["requested"], {"x": 20., "y": 0.})
        self.assertTrue(overlay["marker_is_direction_only"])

    def test_missing_or_corrupt_image_never_falls_back_to_disabled_grid(self):
        for index, images in enumerate(({}, {"overview": snapshot()["images"]["fused"]},
                                        {"grid": snapshot()["images"]["fused"]}, {"fused": "not base64"})):
            wire = "bad-" + str(index)
            source = snapshot(stamp=300 + index)
            source["images"] = images
            self.archive.update_snapshot(source)
            command = payload(command=wire)
            command["archive_context"]["source_snapshot_id"] = source["snapshot_id"]
            self.enqueue(command)
            result = self.completed(wire)
            self.assertEqual(result["status"], "error")
            if "fused" not in images:
                self.assertEqual(result["error"], "fused_image_unavailable")
            self.assertFalse(Path(result["image_path"]).exists())
            self.assertFalse(Path(result["source_image_path"]).exists())
            self.assertTrue(self.record(result)["receipt"]["accepted"])

    def test_missing_geometry_keeps_original_without_annotation(self):
        source = snapshot()
        source["views"].pop("fused")
        self.archive.update_snapshot(source)
        self.enqueue()
        result = self.completed()
        self.assertEqual(result["error"], "missing_map_bounds")
        self.assertTrue(self.record(result)["decision_start"]["available"])
        self.assertEqual(self.record(result)["decision_start"]["pose_stamp_ns"], 105)
        self.assertEqual(Path(result["source_image_path"]).read_bytes(), base64.b64decode(source["images"]["fused"]))
        self.assertFalse(Path(result["image_path"]).exists())

    def test_disk_failure_does_not_escape_worker_or_change_receipt(self):
        self.archive.close()
        blocked = Path(self.temp.name) / "file"
        blocked.write_text("not a directory")
        self.archive = LidarGoalArchive(blocked)
        self.addCleanup(self.archive.close)
        self.archive.update_snapshot(snapshot())
        self.enqueue()
        self.assertEqual(self.completed()["error"], "archive_record_write_failed")
        self.assertTrue(self.archive._worker.is_alive())

    def test_slow_worker_does_not_lose_pinned_frame_when_cache_evicts(self):
        entered, release = threading.Event(), threading.Event()
        real_write = module._atomic_write
        threads = []
        def slow_write(*args):
            threads.append(threading.current_thread().name)
            entered.set()
            release.wait(2)
            return real_write(*args)
        with patch.object(module, "_atomic_write", side_effect=slow_write):
            self.archive.update_snapshot(snapshot())
            self.enqueue()
            self.assertTrue(entered.wait(2))
            started = time.monotonic()
            self.enqueue(payload(command="wire-two"))
            self.assertLess(time.monotonic() - started, 0.1)
            for stamp in range(1000, 1130):
                self.archive.update_snapshot(snapshot(stamp=stamp))
            self.assertNotIn("map-one:110", self.archive._snapshots)
            release.set()
            self.assertEqual(self.completed()["status"], "saved")
            second = self.completed("wire-two")
            self.assertEqual(self.record(second)["snapshot"]["snapshot_id"], "map-one:110")
        self.assertTrue(all(name == "lidar-goal-archive" for name in threads))

    def test_close_drains_queued_records_and_rejects_new_jobs(self):
        self.archive.update_snapshot(snapshot())
        self.enqueue()
        self.archive.close()
        self.assertEqual(self.completed()["status"], "saved")
        self.assertEqual(self.enqueue(payload(command="later"))["error"], "archive_closed")

    def test_invalid_enqueue_is_an_archive_error_only(self):
        self.assertEqual(self.enqueue({"x": 2, "y": 3})["error"], "missing_command_id")
        self.enqueue(submitted_ns=0)
        self.assertEqual(self.completed()["error"], "invalid_submitted_timestamp")

    def test_explicit_conflicting_receipt_map_is_not_rewritten(self):
        receipt = {"accepted": True, "map_session_id": "other-map"}
        self.archive.update_snapshot(snapshot())
        self.enqueue(receipt=receipt)
        result = self.completed()
        self.assertEqual(result["error"], "map_session_mismatch")
        self.assertEqual(self.record(result)["receipt"], receipt)
        self.assertFalse(Path(result["image_path"]).exists())
        self.assertTrue(Path(result["source_image_path"]).exists())

    def test_duplicate_snapshot_identity_never_replaces_original(self):
        source = snapshot()
        self.archive.update_snapshot(source)
        other = snapshot()
        other["views"] = {}
        self.archive.update_snapshot(other)
        self.enqueue()
        self.assertEqual(self.completed()["status"], "saved")


if __name__ == "__main__":
    unittest.main()
