"""Metric decisions retain backend-only radar evidence without model map reads."""
import base64
import copy
import io
import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from PIL import Image

from agent_harness.lidar_goal_archive import LidarGoalArchive
from test_lidar_archive_bridge import bridge
from test_lidar_goal_archive import cropped_snapshot
from test_lidar_grid import cloud_message, grid_message


class SubmissionArchiveTests(unittest.TestCase):
    def prepare(self, *, layers=True, max_pending=32, receipt=None):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        archive = LidarGoalArchive(directory.name, max_pending=max_pending)
        self.addCleanup(archive.close)
        value, client = bridge(receipt)
        value.archive = archive
        value.received["state"] = time.monotonic()
        value.state_cache.update(observation_stamp_ns=time.time_ns(),
                                 pose={"x": 0., "y": 0., "yaw": 0.}, pose_stamp_ns=time.time_ns())
        if layers:
            value.update_esdf(grid_message(width=101, height=101, cells=[1] * 10201, x=-5.05, y=-5.05))
            value.update_obstacles(cloud_message(points=((-5., 5.),)))
        return value, client, archive

    def command(self, identifier="one", **values):
        return {"op": "set_lidar_goal", "goal_id": identifier, "owner_id": "owner",
                "x": 2., "y": 3., "reason": "offline metric goal",
                "archive_context": {"task_id": "metric-decisions", "request_id": identifier,
                                    "tool": "robot_goal"}, **values}

    def completed(self, archive, identifier="one"):
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            result = archive.lookup(identifier)
            if result and result["status"] != "queued":
                return result
            time.sleep(.005)
        self.fail("decision archive worker did not finish")

    def record(self, result):
        return json.loads(Path(result["record_path"]).read_text())

    def test_metric_submission_freezes_before_dispatch_and_does_not_wait_for_render(self):
        value, client, archive = self.prepare()
        original_pose = copy.deepcopy(value.state_cache["pose"])
        original_pose_stamp = value.state_cache["pose_stamp_ns"]
        original_stamps = {"/esdf_map": value.layers["esdf"]["stamp_ns"],
                           "/dynamic_obstacles": value.layers["obstacles"]["stamp_ns"]}
        entered, release = threading.Event(), threading.Event()
        render = value.observe

        def delayed(*args, **kwargs):
            self.assertIsNotNone(kwargs.get("_frozen"))
            entered.set()
            if not release.wait(3):
                raise RuntimeError("test render was not released")
            return render(*args, **kwargs)

        command = self.command()
        untouched = copy.deepcopy(command)
        actual_time_ns = time.time_ns
        try:
            with patch.object(value, "observe", side_effect=delayed):
                started = time.monotonic()
                result = value.request(command)
                self.assertLess(time.monotonic() - started, .5)
                self.assertTrue(result["accepted"])
                self.assertEqual(result["map_session_id"], "")
                self.assertEqual(result["radar_archive"]["status"], "queued")
                self.assertTrue(entered.wait(1))
                client.call_async.assert_called_once()
                self.assertEqual(command, untouched)
                self.assertNotIn("image_base64", json.dumps(result))
                # Movement and a map reset after dispatch cannot change evidence.
                value.update("state", SimpleNamespace(data=json.dumps({
                    **value.state_cache, "map_session_id": "new-map",
                    "pose": {"x": 99., "y": 99., "yaw": 1.},
                    "pose_stamp_ns": time.time_ns(), "observation_stamp_ns": time.time_ns()})))
                value.update_esdf(grid_message())
                value.update_obstacles(cloud_message())
                # Simulate a worker starting long after capture. Freshness and
                # source ages must use capture time, while render time stays real.
                with patch("agent_harness.lidar_ros.time.time_ns", side_effect=lambda: actual_time_ns() + 10_000_000_000):
                    release.set()
                    completed = self.completed(archive)
        finally:
            release.set()
        self.assertEqual(completed["status"], "saved", completed)
        record = self.record(completed)
        snapshot = record["snapshot"]
        self.assertEqual(record["snapshot_origin"], "bridge_submission")
        self.assertTrue(snapshot["archive_only"])
        self.assertEqual(snapshot["map_session_id"], "actual-map")
        self.assertEqual(snapshot["pose"], original_pose)
        self.assertEqual(snapshot["pose_stamp_ns"], original_pose_stamp)
        self.assertEqual(snapshot["source_stamps_ns"], original_stamps)
        self.assertLess(snapshot["source_age_s"], 1.)
        self.assertLessEqual(snapshot["captured_stamp_ns"], record["submitted_ns"])
        self.assertGreater(snapshot["rendered_stamp_ns"], record["submitted_ns"] + 9_000_000_000)
        self.assertEqual((record["target"]["x"], record["target"]["y"]), (2., 3.))
        self.assertEqual(record["receipt"]["accepted"], result["accepted"])
        self.assertTrue(Path(completed["image_path"]).is_file())
        self.assertTrue(Path(completed["full_source_image_path"]).is_file())
        with Image.open(completed["source_image_path"]) as image:
            self.assertEqual(image.getpixel((0, 0)), (230, 81, 0))
            self.assertEqual(image.getpixel((50, 50)), (68, 156, 255))
        full = archive.snapshot_full_image(record["source_snapshot_id"], "actual-map")
        self.assertEqual(full["status"], "available")
        self.assertEqual(Path(completed["full_source_image_path"]).read_bytes(), base64.b64decode(full["data"]))
        self.assertIsNone(value.snapshot_cache, "archive rendering must not publish a stale map into live state")

    def test_queue_points_and_empty_source_context_get_backend_snapshot_and_real_coordinates(self):
        for operation, kind in ((1, "intermediate"), (2, "final"), (5, "final")):
            with self.subTest(operation=operation):
                value, client, archive = self.prepare(receipt={"ok": True, "accepted": True, "status": "queued"})
                command = self.command(op="manage_lidar_queue_v2", request_id="queue", operation=operation,
                                       waypoint_id="door", clear_intermediates=False, x=20., y=25.)
                command.pop("goal_id")
                command["archive_context"]["source_snapshot_id"] = ""
                result = value.request(command)
                self.assertTrue(result["accepted"])
                completed = self.completed(archive, "queue")
                self.assertEqual(completed["status"], "saved", completed)
                record = self.record(completed)
                self.assertEqual(record["kind"], kind)
                self.assertEqual(record["receipt"]["status"], "queued")
                self.assertEqual((record["target"]["x"], record["target"]["y"]), (20., 25.))
                self.assertTrue(record["source_snapshot_id"])
                self.assertTrue(record["snapshot"]["archive_only"])
                self.assertTrue(Path(completed["image_path"]).is_file())
                client.call_async.assert_called_once()

    def test_unavailable_snapshot_or_capture_failure_does_not_change_motion_acceptance(self):
        for capture_failure in (False, True):
            with self.subTest(capture_failure=capture_failure):
                value, client, archive = self.prepare(layers=False)
                if capture_failure:
                    with patch.object(value, "_freeze_decision_layers", side_effect=RuntimeError("capture")):
                        result = value.request(self.command())
                else:
                    result = value.request(self.command())
                self.assertTrue(result["accepted"])
                client.call_async.assert_called_once()
                completed = self.completed(archive)
                self.assertEqual(completed["status"], "error")
                self.assertEqual(completed["error"],
                                 "decision_snapshot_capture_failed" if capture_failure else "esdf_not_received")
                self.assertTrue(self.record(completed)["receipt"]["accepted"])
                self.assertFalse(Path(completed["image_path"]).exists())

    def test_rejected_and_unknown_dispatch_receipts_are_preserved_without_retry(self):
        receipts = ({"ok": False, "accepted": False, "error": "manual_takeover"},
                    {"ok": False, "error": "navigation_service_timeout"})
        for receipt in receipts:
            with self.subTest(receipt=receipt):
                value, client, archive = self.prepare(receipt=receipt)
                result = value.request(self.command())
                self.assertEqual({key: item for key, item in result.items() if key != "radar_archive"}, receipt)
                completed = self.completed(archive)
                self.assertEqual(completed["status"], "saved", completed)
                self.assertEqual(self.record(completed)["receipt"], receipt)
                client.call_async.assert_called_once()

    def test_explicit_historical_snapshot_is_not_rendered_or_replaced(self):
        for available in (True, False):
            with self.subTest(available=available):
                value, client, archive = self.prepare()
                historical = cropped_snapshot(session="actual-map")
                if available:
                    archive.update_snapshot(historical)
                command = self.command()
                command["archive_context"]["source_snapshot_id"] = historical["snapshot_id"]
                with patch.object(value, "observe", side_effect=AssertionError("must keep the explicit frame")) as observe:
                    result = value.request(command)
                    completed = self.completed(archive)
                self.assertTrue(result["accepted"])
                observe.assert_not_called()
                if available:
                    self.assertEqual(completed["status"], "saved", completed)
                    self.assertEqual(Path(completed["source_image_path"]).read_bytes(),
                                     base64.b64decode(historical["images"]["fused"]))
                else:
                    self.assertEqual(completed["error"], "source_snapshot_unavailable")
                self.assertEqual(self.record(completed)["source_snapshot_id"], historical["snapshot_id"])

    def test_archive_queue_is_bounded_without_rejecting_motion(self):
        value, client, archive = self.prepare(max_pending=1)
        entered, release = threading.Event(), threading.Event()
        render = value.observe
        def delayed(*args, **kwargs):
            entered.set()
            if not release.wait(3):
                raise RuntimeError("test render was not released")
            return render(*args, **kwargs)
        try:
            with patch.object(value, "observe", side_effect=delayed):
                first = value.request(self.command("one"))
                self.assertTrue(entered.wait(1))
                second = value.request(self.command("two"))
                third = value.request(self.command("three"))
                self.assertTrue(all(result["accepted"] for result in (first, second, third)))
                self.assertEqual(first["radar_archive"]["status"], "queued")
                self.assertEqual(second["radar_archive"]["status"], "queued")
                self.assertEqual(third["radar_archive"]["error"], "archive_queue_full")
                self.assertEqual(client.call_async.call_count, 3)
                release.set()
                self.assertEqual(self.completed(archive)["status"], "saved")
                self.assertEqual(self.completed(archive, "two")["status"], "saved")
        finally:
            release.set()

    def test_repeated_command_id_reuses_archive_without_rendering_again(self):
        value, client, archive = self.prepare()
        render = value.observe
        with patch.object(value, "observe", wraps=render) as observe:
            first = value.request(self.command())
            completed = self.completed(archive)
            second = value.request(self.command())
        self.assertTrue(first["accepted"] and second["accepted"])
        self.assertEqual(second["radar_archive"], completed)
        observe.assert_called_once()


if __name__ == "__main__":
    unittest.main()
