"""Image fidelity, bounded scheduling and isolation without any robot tools."""
import base64
import copy
import io
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from PIL import Image

from agent_harness import information_archive as module
from agent_harness.information_archive import InformationArchive
from agent_harness.lidar_goal_archive import LidarGoalArchive


def image_bytes(kind="PNG"):
    stream = io.BytesIO()
    Image.new("RGB", (17, 11), (42, 89, 121)).save(stream, format=kind)
    return stream.getvalue()


def payload(identifier="observation-one", task="任务/../../doors", sources=("phone",)):
    return {"observation_id": identifier, "task_id": task, "owner_id": "owner-one",
            "tool": "robot_observe", "arguments": {"sources": list(sources)},
            "requested_ns": 1000000000, "returned_ns": 2000000000,
            "result": {"ok": True, "observations": [
                {"source": source, "stamp_ns": 900000000, "image_indices": [index + 1], "fresh": True}
                for index, source in enumerate(sources)]},
            "images": [{"source": source, "image_index": index + 1, "mime_type": "image/png",
                        "data": base64.b64encode(image_bytes()).decode("ascii")}
                       for index, source in enumerate(sources)]}


class InformationArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.archive = InformationArchive(self.temp.name)
        self.addCleanup(self.archive.close)

    def completed(self, identifier="observation-one", archive=None):
        archive = archive or self.archive
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            description = archive.lookup(identifier)
            if description and description["status"] != "queued":
                return description
            time.sleep(.005)
        self.fail("worker did not finish")

    def record(self, description):
        return json.loads(Path(description["record_path"]).read_text())

    def test_preserves_original_bytes_dimensions_source_indices_and_times(self):
        value = payload(sources=("phone", "phone_hd", "route_map", "route_screen", "map_fused"))
        # The tools may return either PNG screenshots or JPEG camera frames.
        value["images"][0].update(mime_type="image/jpeg", data=base64.b64encode(image_bytes("JPEG")).decode("ascii"))
        before = copy.deepcopy(value)
        description = self.archive.enqueue(value)
        self.assertEqual(description["status"], "queued")
        saved = self.completed()
        self.assertEqual(saved["status"], "saved")
        record = self.record(saved)
        self.assertEqual(record["result"], value["result"])
        self.assertEqual(record["arguments"], value["arguments"])
        self.assertEqual(record["requested_ns"], 1000000000)
        self.assertEqual(record["returned_ns"], 2000000000)
        for frame, metadata in zip(value["images"], record["images"]):
            self.assertEqual(Path(metadata["path"]).read_bytes(), base64.b64decode(frame["data"]))
            self.assertEqual((metadata["width"], metadata["height"]), (17, 11))
            self.assertEqual(metadata["source"], frame["source"])
            self.assertEqual(metadata["image_index"], frame["image_index"])
        self.assertNotIn('"data":', Path(saved["record_path"]).read_text())
        self.assertEqual(value, before)

    def test_mixed_request_saves_fused_and_phone_but_never_disabled_grid(self):
        value = payload(sources=("map_grid", "phone", "map_fused", "map_overview"))
        # Excluded frames must not be decoded or prevent the useful images saving.
        value["images"][0]["data"] = "not base64"
        value["images"][3]["data"] = "not base64"
        before = copy.deepcopy(value)
        self.assertEqual(self.archive.enqueue(value)["status"], "queued")
        saved = self.completed()
        self.assertEqual(saved["status"], "saved")
        self.assertEqual([(image["source"], image["image_index"]) for image in saved["images"]],
                         [("phone", 2), ("map_fused", 3)])
        for frame, image in zip(value["images"][1:3], saved["images"]):
            self.assertEqual(Path(image["path"]).read_bytes(), base64.b64decode(frame["data"]))
        self.assertEqual(self.record(saved)["result"], value["result"])
        self.assertEqual(len(list(Path(self.temp.name).rglob("*.png"))), 2)
        self.assertFalse(list(Path(self.temp.name).rglob("*map_overview*")))
        self.assertFalse(list(Path(self.temp.name).rglob("*map_grid*")))
        self.assertEqual(value, before)

    def test_disabled_or_retired_map_only_request_writes_nothing(self):
        for source in ("map_grid", "map_overview", "map_local"):
            result = self.archive.enqueue(payload(sources=(source,)))
            self.assertEqual(result["status"], "skipped")
            self.assertEqual(result["reason"], "retired_map_not_archived")
        self.assertIsNone(self.archive.lookup("observation-one"))
        self.assertEqual(self.archive._active_count, 0)
        self.assertEqual(self.archive._active_bytes, 0)
        self.assertEqual(list(Path(self.temp.name).rglob("*")), [])

    def test_each_call_records_identical_bytes_separately_without_overwrite(self):
        first = payload()
        second = payload(identifier="next-observation")
        self.archive.enqueue(first)
        self.archive.enqueue(second)
        one, two = self.completed(), self.completed("next-observation")
        self.assertNotEqual(one["record_path"], two["record_path"])
        self.assertNotEqual(one["images"][0]["path"], two["images"][0]["path"])
        self.assertEqual(Path(one["images"][0]["path"]).read_bytes(), Path(two["images"][0]["path"]).read_bytes())
        self.assertEqual(len(list(Path(self.temp.name).rglob("*.json"))), 2)

    def test_replayed_observation_identity_deduplicates(self):
        first = self.archive.enqueue(payload())
        second = self.archive.enqueue(payload())
        self.assertEqual(first["record_path"], second["record_path"])
        saved = self.completed()
        self.assertEqual(self.archive.enqueue(payload()), saved)
        self.assertEqual(len(list(Path(self.temp.name).rglob("*.json"))), 1)

    def test_metadata_snapshot_is_not_mutated_by_caller(self):
        entered, release = threading.Event(), threading.Event()
        real_save = self.archive._save
        def delayed(job):
            entered.set(); release.wait(2)
            return real_save(job)
        with patch.object(self.archive, "_save", side_effect=delayed):
            value = payload()
            self.archive.enqueue(value)
            self.assertTrue(entered.wait(1))
            value["result"]["observations"][0]["stamp_ns"] = 999
            value["images"][0]["data"] = "bad"
            release.set()
            saved = self.completed()
        self.assertEqual(saved["status"], "saved")
        self.assertEqual(self.record(saved)["result"]["observations"][0]["stamp_ns"], 900000000)

    def test_slow_io_does_not_block_enqueue_and_queue_is_bounded(self):
        self.archive.close()
        self.archive = InformationArchive(self.temp.name, max_jobs=2)
        self.addCleanup(self.archive.close)
        entered, release = threading.Event(), threading.Event()
        real_write = module._atomic_write
        writing_threads = []
        def delayed(*args):
            writing_threads.append(threading.current_thread().name)
            entered.set(); release.wait(2)
            return real_write(*args)
        with patch.object(module, "_atomic_write", side_effect=delayed):
            self.archive.enqueue(payload())
            self.assertTrue(entered.wait(1))
            started = time.monotonic()
            second = self.archive.enqueue(payload(identifier="two"))
            dropped = self.archive.enqueue(payload(identifier="three"))
            self.assertLess(time.monotonic() - started, .1)
            self.assertEqual(second["status"], "queued")
            self.assertEqual((dropped["status"], dropped["error"]), ("dropped", "archive_queue_full"))
            self.assertIsNone(self.archive.lookup("three"))
            release.set()
            self.assertEqual(self.completed()["status"], "saved")
            self.assertEqual(self.completed("two")["status"], "saved")
        self.assertEqual(set(writing_threads), {"information-archive"})

    def test_byte_budget_rejects_before_creating_any_file(self):
        small = InformationArchive(Path(self.temp.name) / "small", max_bytes=10)
        self.addCleanup(small.close)
        result = small.enqueue(payload())
        self.assertEqual(result["status"], "dropped")
        self.assertFalse((Path(self.temp.name) / "small").exists())

    def test_invalid_image_keeps_failure_record_and_other_image(self):
        value = payload(sources=("phone", "route_screen"))
        value["images"][0]["data"] = "not base64"
        self.archive.enqueue(value)
        saved = self.completed()
        self.assertEqual(saved["status"], "error")
        self.assertEqual([i["status"] for i in saved["images"]], ["error", "saved"])
        self.assertFalse(Path(saved["images"][0]["path"]).exists())
        self.assertTrue(Path(saved["images"][1]["path"]).exists())
        self.assertTrue(self.record(saved)["result"]["ok"])
        self.archive.enqueue(payload(identifier="next"))
        self.assertEqual(self.completed("next")["status"], "saved")

    def test_mime_mismatch_is_recorded_not_reencoded(self):
        value = payload()
        value["images"][0]["mime_type"] = "image/jpeg"
        self.archive.enqueue(value)
        saved = self.completed()
        self.assertEqual(saved["status"], "error")
        self.assertFalse(Path(saved["images"][0]["path"]).exists())

    def test_invalid_full_source_is_partial_and_preserves_model_pixels(self):
        value = payload(sources=("map_fused",))
        value["full_source_images"] = [{"source": "map_fused", "image_index": 1,
            "status": "available", "data": "not base64", "mime_type": "image/png",
            "source_snapshot_id": "map-one:110", "map_session_id": "map-one", "geometry": {"xmin": -10}}]
        self.archive.enqueue(value)
        saved = self.completed()
        self.assertEqual(saved["status"], "partial")
        self.assertEqual(saved["images"][0]["status"], "saved")
        self.assertEqual(Path(saved["images"][0]["path"]).read_bytes(), base64.b64decode(value["images"][0]["data"]))
        self.assertEqual(saved["full_source_images"][0]["error"], "full_source_image_write_failed")
        self.assertNotIn("geometry", saved["full_source_images"][0])
        self.assertEqual(self.record(saved)["full_source_images"][0]["geometry"], {"xmin": -10})

    def test_full_source_bytes_participate_in_queue_budget(self):
        value = payload(sources=("map_fused",))
        value["full_source_images"] = [{"source": "map_fused", "image_index": 1,
            "status": "available", "data": "A" * 100000, "mime_type": "image/png",
            "source_snapshot_id": "map-one:110", "map_session_id": "map-one", "geometry": {}}]
        archive = InformationArchive(Path(self.temp.name) / "source-budget", max_bytes=10000)
        self.addCleanup(archive.close)
        result = archive.enqueue(value)
        self.assertEqual((result["status"], result["error"]), ("dropped", "archive_queue_full"))
        self.assertIsNone(archive.lookup("observation-one"))
        self.assertFalse((Path(self.temp.name) / "source-budget").exists())

    def test_disk_failure_cannot_kill_worker_or_escape_to_observation(self):
        with patch.object(module, "_atomic_write", side_effect=OSError("disk full")):
            self.archive.enqueue(payload())
            saved = self.completed()
        self.assertEqual(saved["error"], "archive_record_write_failed")
        self.assertTrue(self.archive._worker.is_alive())
        self.archive.enqueue(payload(identifier="next"))
        self.assertEqual(self.completed("next")["status"], "saved")

    def test_information_and_decision_use_separate_directories_same_task(self):
        info = self.archive.enqueue(payload(task="../../task"))
        radar = LidarGoalArchive(self.temp.name)
        self.addCleanup(radar.close)
        decision = radar.enqueue({"goal_id": "goal", "x": 1, "y": 2,
                                  "archive_context": {"task_id": "../../task"}}, {"accepted": True},
                                 submitted_ns=1, map_session_id="map")
        self.assertEqual(Path(info["directory"]).name, "提取信息")
        self.assertEqual(Path(decision["directory"]).name, "决策")
        self.assertEqual(Path(info["directory"]).parent, Path(decision["directory"]).parent)
        self.assertEqual(Path(info["directory"]).parent.parent, Path(self.temp.name))
        self.assertEqual(self.completed()["status"], "saved")

    def test_shutdown_is_bounded_and_new_jobs_are_rejected(self):
        entered, release = threading.Event(), threading.Event()
        real_write = module._atomic_write
        def delayed(*args):
            entered.set(); release.wait(3)
            return real_write(*args)
        with patch.object(module, "_atomic_write", side_effect=delayed):
            self.archive.enqueue(payload())
            self.assertTrue(entered.wait(1))
            start = time.monotonic()
            self.archive.close()
            self.assertLess(time.monotonic() - start, 1.3)
            self.assertEqual(self.archive.enqueue(payload(identifier="closed"))["error"], "archive_closed")
            release.set()
            self.assertEqual(self.completed()["status"], "saved")
        self.archive._worker.join(timeout=1)
        self.assertFalse(self.archive._worker.is_alive())

    def test_finished_metadata_is_bounded_without_deleting_files(self):
        archive = InformationArchive(Path(self.temp.name) / "bounded", max_completed=1)
        self.addCleanup(archive.close)
        archive.enqueue(payload(identifier="one")); one = self.completed("one", archive)
        archive.enqueue(payload(identifier="two")); self.completed("two", archive)
        self.assertIsNone(archive.lookup("one"))
        self.assertTrue(Path(one["record_path"]).exists())
        self.assertEqual(archive._active_count, 0)
        self.assertEqual(archive._active_bytes, 0)

    def test_invalid_frames_or_metadata_never_enter_queue(self):
        for alter in [lambda p:p.update(images=[]), lambda p:p.update(requested_ns=0),
                      lambda p:p.update(returned_ns=True), lambda p:p.update(result=[]),
                      lambda p:p["images"][0].update(source="unknown_map"),
                      lambda p:p["images"][0].update(image_index=True)]:
            value = payload(); alter(value)
            self.assertEqual(self.archive.enqueue(value)["status"], "error")
        self.assertIsNone(self.archive.lookup("observation-one"))
        self.assertEqual(self.archive._active_count, 0)

    def test_shared_directory_environment_override(self):
        with patch.dict(os.environ,
                        {"LONGAN_NAVIGATION_ARCHIVE_DIR": self.temp.name}):
            other = InformationArchive()
            self.addCleanup(other.close)
            self.assertEqual(other.root, Path(self.temp.name))


if __name__ == "__main__":
    unittest.main()
