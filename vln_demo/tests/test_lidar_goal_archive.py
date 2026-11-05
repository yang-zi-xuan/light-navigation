"""Archive scheduling and geometry, with fake snapshots and no robot commands."""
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
    images = {}
    for view, size, color in (("overview", (360, 400), (12, 34, 56)), ("local", (260, 340), (45, 51, 59))):
        output = io.BytesIO()
        Image.new("RGB", size, color).save(output, format="PNG")
        images[view] = base64.b64encode(output.getvalue()).decode("ascii")
    value = {"map_session_id": session, "snapshot_id": session + ":1", "rendered_stamp_ns": stamp,
             "observation_stamp_ns": 90, "frame_id": "map", "pose": {"x": 0, "y": 0, "yaw": 0},
             "images": images,
             "views": {"overview": {"xmin": -13, "xmax": 13, "ymin": -11, "ymax": 11,
                                     "pixels_per_metre": 10, "plot_rect": [60, 65, 320, 285]},
                       "local": {"xmin": -8, "xmax": 8, "ymin": -8, "ymax": 8,
                                 "pixels_per_metre": 10, "plot_rect": [60, 65, 220, 225]}}}
    if target:
        value["active_goal"] = target
    return value


def payload(command="wire-one", request="target_01", task="library_walk", operation=None):
    value = {"op": "set_lidar_goal", "goal_id": command, "owner_id": "owner-one", "x": 2, "y": 3,
             "reason": "advance toward the exit", "archive_context": {
                 "task_id": task, "request_id": request, "tool": "robot_goal"}}
    if operation:
        value.update(op="manage_lidar_queue_v2", request_id=value.pop("goal_id"), operation=operation,
                     waypoint_id="door", before_id="", clear_intermediates=False)
        value["archive_context"]["tool"] = {1: "robot_add_waypoint", 2: "robot_set_final", 5: "robot_append_final"}[operation]
    return value


class LidarGoalArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.archive = LidarGoalArchive(self.temp.name, wait_timeout_s=0.15)
        self.addCleanup(self.temp.cleanup)
        self.addCleanup(self.archive.close)

    def enqueue(self, command=None, receipt=None, **kwargs):
        return self.archive.enqueue(command or payload(), receipt if receipt is not None else {"accepted": True, "ok": True},
                                    submitted_ns=kwargs.get("submitted_ns", 100),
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

    def test_saves_post_submission_original_and_correct_marker_without_mutation(self):
        source = snapshot()
        command = payload()
        receipt = {"accepted": True, "ok": True, "map_session_id": ""}
        original = copy.deepcopy((source, command, receipt))
        queued = self.enqueue(command, receipt)
        self.assertEqual(queued["status"], "queued")
        self.archive.update_snapshot(source)
        result = self.completed()
        self.assertEqual(result["status"], "saved")
        record = self.record(result)
        self.assertEqual(record["receipt"], receipt)
        self.assertEqual(record["snapshot"]["rendered_stamp_ns"], 110)
        self.assertEqual(record["snapshot"]["view"], "local")
        self.assertEqual(record["overlay"]["view"], "local")
        self.assertEqual(record["overlay"]["source_image_size"], [260, 340])
        self.assertEqual(record["overlay"]["target_pixel"], [160, 115])
        self.assertNotIn("images", record["snapshot"])
        self.assertEqual(Path(result["source_image_path"]).read_bytes(), base64.b64decode(source["images"]["local"]))
        with Image.open(result["image_path"]) as image:
            self.assertEqual(image.getpixel((160, 115)), MODEL_TARGET)
        self.assertEqual((source, command, receipt), original)

    def test_no_pre_submission_frame_is_relabelled_as_post_submission(self):
        self.archive.update_snapshot(snapshot(stamp=99))
        self.enqueue()
        result = self.completed()
        self.assertEqual((result["status"], result["error"]), ("missing", "post_submit_snapshot_timeout"))
        self.assertFalse(Path(result["image_path"]).exists())
        self.assertNotIn("snapshot", self.record(result))

    def test_same_rendered_timestamp_is_eligible(self):
        self.enqueue()
        self.archive.update_snapshot(snapshot(stamp=100))
        self.assertEqual(self.completed()["status"], "saved")

    def test_frame_from_a_different_map_is_never_used(self):
        self.enqueue()
        self.archive.update_snapshot(snapshot(session="another-map"))
        result = self.completed()
        self.assertEqual((result["status"], result["error"]), ("missing", "map_session_changed"))
        self.assertFalse(Path(result["image_path"]).exists())

    def test_missing_map_identity_is_recorded_without_guessing(self):
        self.enqueue(map_session_id="")
        self.archive.update_snapshot(snapshot())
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
            self.assertIn("_" + record["kind"] + "_", Path(result["image_path"]).name)
            self.assertEqual(record["target"]["waypoint_id"], "door")
            self.assertFalse(record["target"]["clear_intermediates"])
            self.assertEqual(record["receipt"]["waypoint_queue"], receipt["waypoint_queue"])
        self.assertEqual(results[0]["directory"], results[1]["directory"])

    def test_identical_wire_command_has_one_record(self):
        first = self.enqueue()
        second = self.enqueue()
        self.assertEqual(first["record_path"], second["record_path"])
        self.archive.update_snapshot(snapshot())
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
        self.assertIn("request", Path(result["image_path"]).name)

    def test_outside_target_uses_existing_edge_marker(self):
        command = payload()
        command["x"] = 10  # Visible in overview, but outside the local viewport.
        self.enqueue(command)
        self.archive.update_snapshot(snapshot())
        result = self.completed()
        self.assertEqual(result["status"], "saved")
        overlay = self.record(result)["overlay"]
        self.assertEqual(overlay["view"], "local")
        self.assertFalse(overlay["target_visible"])
        self.assertEqual(overlay["requested"]["x"], 10)
        self.assertLessEqual(overlay["marker_pixel"][0], 220)
        self.assertGreater(overlay["target_pixel"][0], 220)

    def test_missing_or_corrupt_image_writes_failure_metadata(self):
        overview = snapshot()["images"]["overview"]
        for index, images in enumerate(({}, {"overview": overview}, {"local": "not base64", "overview": overview})):
            wire = "bad-" + str(index)
            source = snapshot(stamp=200 + index)
            source["images"] = images
            self.enqueue(payload(command=wire), submitted_ns=200 + index)
            self.archive.update_snapshot(source)
            result = self.completed(wire)
            self.assertEqual(result["status"], "error")
            if "local" not in images:
                self.assertEqual(result["error"], "local_map_image_unavailable")
            self.assertFalse(Path(result["image_path"]).exists())
            self.assertFalse(Path(result["source_image_path"]).exists())
            self.assertEqual(self.record(result)["receipt"]["accepted"], True)

    def test_missing_local_geometry_never_uses_overview_geometry(self):
        source = snapshot()
        source["views"].pop("local")
        self.enqueue()
        self.archive.update_snapshot(source)
        result = self.completed()
        self.assertEqual(result["error"], "missing_map_bounds")
        self.assertEqual(Path(result["source_image_path"]).read_bytes(), base64.b64decode(source["images"]["local"]))
        self.assertFalse(Path(result["image_path"]).exists())

    def test_disk_failure_does_not_escape_worker_or_change_receipt(self):
        self.archive.close()
        blocked = Path(self.temp.name) / "file"
        blocked.write_text("not a directory")
        self.archive = LidarGoalArchive(blocked, wait_timeout_s=0.1)
        self.addCleanup(self.archive.close)
        self.enqueue()
        self.archive.update_snapshot(snapshot())
        result = self.completed()
        self.assertEqual(result["error"], "archive_record_write_failed")
        self.assertTrue(self.archive._worker.is_alive())

    def test_slow_worker_does_not_block_enqueue_or_snapshot_callback(self):
        entered, release = threading.Event(), threading.Event()
        real_write = module._atomic_write
        threads = []

        def slow_write(*args):
            threads.append(threading.current_thread().name)
            entered.set()
            release.wait(2)
            return real_write(*args)

        with patch.object(module, "_atomic_write", side_effect=slow_write):
            self.enqueue()
            self.archive.update_snapshot(snapshot())
            self.assertTrue(entered.wait(2))
            started = time.monotonic()
            self.enqueue(payload(command="wire-two"))
            self.archive.update_snapshot(snapshot(stamp=120))
            self.assertLess(time.monotonic() - started, 0.1)
            release.set()
            self.assertEqual(self.completed()["status"], "saved")
            self.assertEqual(self.completed("wire-two")["status"], "saved")
        self.assertTrue(all(name == "lidar-goal-archive" for name in threads))

    def test_close_wakes_pending_frame_wait_and_rejects_new_jobs(self):
        self.archive.wait_timeout_s = 30
        self.enqueue()
        started = time.monotonic()
        self.archive.close()
        self.assertLess(time.monotonic() - started, 1.1)
        result = self.completed()
        self.assertEqual(result["error"], "archive_closed")
        refused = self.enqueue(payload(command="later"))
        self.assertEqual(refused["error"], "archive_closed")
        self.assertIsNone(self.archive.lookup("later"))

    def test_invalid_enqueue_is_an_archive_error_only(self):
        self.assertEqual(self.enqueue({"x": 2, "y": 3})["error"], "missing_command_id")
        self.enqueue(submitted_ns=0)
        self.assertEqual(self.completed()["error"], "invalid_submitted_timestamp")

    def test_archive_directory_override_is_respected(self):
        with patch.dict(module.os.environ, {"LONGAN_NAVIGATION_ARCHIVE_DIR": self.temp.name}):
            self.assertEqual(module.default_archive_dir(), Path(self.temp.name))

    def test_explicit_conflicting_receipt_map_is_not_rewritten(self):
        receipt = {"accepted": True, "map_session_id": "other-map"}
        self.enqueue(receipt=receipt)
        self.archive.update_snapshot(snapshot())
        result = self.completed()
        self.assertEqual(result["error"], "map_session_mismatch")
        self.assertEqual(self.record(result)["receipt"], receipt)
        self.assertFalse(Path(result["image_path"]).exists())
        self.assertTrue(Path(result["source_image_path"]).exists())

    def test_malformed_snapshot_keeps_original_and_worker_continues(self):
        source = snapshot()
        source["views"] = []
        self.enqueue()
        self.archive.update_snapshot(source)
        result = self.completed()
        self.assertEqual(result["error"], "missing_map_bounds")
        self.assertTrue(Path(result["source_image_path"]).exists())
        self.assertFalse(Path(result["image_path"]).exists())
        self.assertTrue(self.archive._worker.is_alive())
        self.enqueue(payload(command="next-wire"), submitted_ns=120)
        self.archive.update_snapshot(snapshot(stamp=120))
        self.assertEqual(self.completed("next-wire")["status"], "saved")


if __name__ == "__main__":
    unittest.main()
