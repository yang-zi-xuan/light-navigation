"""The public event journal must never couple disk availability to navigation."""
from base64 import b64encode
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from agent_harness import decision_journal
from agent_harness.decision_journal import DecisionJournal, MAX_EVENT_BYTES, safe_emit, safe_emit_with_images, task_directory


def records(root):
    return [json.loads(line) for path in sorted(Path(root).glob("*.jsonl"))
            for line in path.read_text(encoding="utf-8").splitlines()]


def wait_until(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(.005)
    return bool(predicate())


class JournalTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix="decision-journal-")
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)

    def journal(self, **kwargs):
        journal = DecisionJournal("test", root=self.root, **kwargs)
        self.addCleanup(journal.close)
        return journal

    def test_astra_log_override_takes_precedence_and_legacy_override_still_works(self):
        with patch.dict(os.environ, {"LONGAN_DECISION_LOG_DIR": "legacy"}, clear=True):
            self.assertEqual(decision_journal.default_log_dir(), Path("legacy"))
            os.environ["ASTRA_DECISION_LOG_DIR"] = "astra"
            self.assertEqual(decision_journal.default_log_dir(), Path("astra"))

    def test_task_identity_and_start_time_align_across_model_and_bridge_streams(self):
        started_ns = 1_700_000_000_000_000_123
        first = {"task_id": "../conversation-one", "task_started_at_ns": started_ns}
        second = {"task_id": "conversation-two", "task_started_at_ns": started_ns + 1}
        runtime = self.journal(archive_model="codex")
        bridge = self.journal(archive_model="ros_bridge")
        runtime.emit("tool.completed", **first)
        runtime.emit("runtime.started", **second)
        bridge.emit("bridge.started")
        bridge.emit("lightnav.inference.finished", archive_model="lightnav", **first)
        bridge.emit("lightnav.tracker.report", **first)
        self.assertTrue(runtime.close())
        self.assertTrue(bridge.close())

        tasks = {}
        for model in ("codex", "lightnav", "ros_bridge"):
            directory = task_directory(self.root, model, **first)
            self.assertRegex(directory.name, r"^2023-11-15_06-13-20_[0-9a-f]{12}$")
            self.assertEqual(directory.parent, self.root / model)
            task, = records(directory)
            self.assertEqual(task["archive_model"], model)
            self.assertEqual(task["task_id"], first["task_id"])
            self.assertEqual(task["task_started_at_ns"], started_ns)
            tasks[model] = directory.name
        self.assertEqual(len(set(tasks.values())), 1)
        self.assertNotEqual(task_directory(self.root, "codex", **second).name, tasks["codex"])
        self.assertEqual(records(task_directory(self.root, "codex", **second))[0]["event"], "runtime.started")
        self.assertEqual(records(self.root / "ros_bridge" / "_service")[0]["event"], "bridge.started")

    def test_task_rotation_keeps_other_tasks_and_matches_image_types_to_paths(self):
        started_ns = 1_700_000_000_000_000_123
        first = {"task_id": "first", "task_started_at_ns": started_ns}
        second = {"task_id": "second", "task_started_at_ns": started_ns}
        journal = self.journal(archive_model="codex", max_files=1, max_part_image_bytes=12)
        jpeg, png = b"jpeg", b"png-preview"
        self.assertTrue(journal.emit_with_images("observation", (jpeg,), observation_id="first-view", **first))
        self.assertTrue(journal.emit_with_images("observation", (jpeg,), call_id="another-call", **second))
        self.assertTrue(journal.emit_with_images("observation", (jpeg, b64encode(png).decode("ascii")),
                            observation_id="second-view", image_mime_types=("image/jpeg", "image/png"), **first))
        self.assertTrue(journal.close())

        first_dir = task_directory(self.root, "codex", **first)
        first_row, = records(first_dir)
        self.assertEqual(first_row["observation_id"], "second-view")
        self.assertEqual(first_row["image_mime_types"], ["image/jpeg", "image/png"])
        paths = [first_dir / relative for relative in first_row["image_paths"]]
        self.assertEqual([path.suffix for path in paths], [".jpg", ".png"])
        self.assertEqual(tuple(path.read_bytes() for path in paths), (jpeg, png))
        self.assertEqual(set(path for path in first_dir.rglob("*") if path.suffix in {".jpg", ".png"}), set(paths))
        second_dir = task_directory(self.root, "codex", **second)
        second_row, = records(second_dir)
        self.assertEqual(second_row["call_id"], "another-call")
        self.assertEqual((second_dir / second_row["image_paths"][0]).read_bytes(), jpeg)

    def test_bad_base64_keeps_return_metadata_without_writing_an_image(self):
        journal = self.journal()
        journal.emit_with_images("observation", ("bad!base64",), observation_id="view", result={"ok": True})
        self.assertTrue(journal.close())
        row, = records(self.root)
        self.assertEqual(row["result"], {"ok": True})
        self.assertEqual(row["image_archive_status"], "invalid_images")
        self.assertNotIn("image_paths", row)

    def test_concurrent_events_keep_unique_monotonic_sequences_and_correlation(self):
        journal = self.journal()
        with ThreadPoolExecutor(max_workers=8) as workers:
            accepted = list(workers.map(lambda index: journal.emit("tool.completed",
                call_id="call-" + str(index), task_id="导航", result={"ok": True}), range(200)))
        self.assertTrue(all(accepted))
        self.assertTrue(journal.close())
        rows = records(self.root)
        self.assertEqual(len(rows), 200)
        self.assertEqual([row["seq"] for row in rows], list(range(1, 201)))
        self.assertEqual({row["call_id"] for row in rows}, {"call-" + str(i) for i in range(200)})
        self.assertEqual({row["stream_id"] for row in rows}, {journal.stream_id})
        self.assertEqual({row["task_id"] for row in rows}, {"导航"})
        self.assertTrue(all(row["timestamp"].endswith("Z") for row in rows))
        self.assertEqual(journal.status()["pending"], 0)

    def test_emit_snapshots_metadata_without_disk_work_on_caller(self):
        journal = self.journal()
        entered, release = threading.Event(), threading.Event()
        append = journal._append_line

        def blocked_append(line):
            entered.set()
            release.wait(2)
            append(line)

        self.addCleanup(release.set)
        with patch.object(journal, "_append_line", side_effect=blocked_append):
            result = {"goal_id": "one", "progress": [0, 1]}
            self.assertTrue(journal.emit("state", result=result))
            self.assertTrue(entered.wait(1))
            result["goal_id"] = "changed"
            result["progress"].append(2)
            self.assertFalse(any(self.root.glob("*.jsonl")))
            release.set()
            self.assertTrue(journal.close())
        self.assertEqual(records(self.root)[0]["result"], {"goal_id": "one", "progress": [0, 1]})

    def test_writer_encodes_snapshots_and_producer_keeps_enqueueing(self):
        journal = self.journal()
        entered, release = threading.Event(), threading.Event()
        encoder_threads = []
        encode = decision_journal._encode

        def blocked_encode(record):
            encoder_threads.append(threading.current_thread())
            entered.set()
            release.wait(2)
            return encode(record)

        with patch.object(decision_journal, "_encode", side_effect=blocked_encode):
            try:
                with patch.object(decision_journal.time, "time_ns", return_value=1_700_000_000_000_000_123):
                    self.assertTrue(journal.emit("one"))
                self.assertTrue(entered.wait(1))
                self.assertTrue(journal.emit("two"))
                self.assertEqual(encoder_threads, [journal._worker])
            finally:
                release.set()
            self.assertTrue(journal.close())
        rows = records(self.root)
        self.assertEqual([row["event"] for row in rows], ["one", "two"])
        self.assertEqual(rows[0]["timestamp_ns"], 1_700_000_000_000_000_123)
        self.assertEqual(rows[0]["timestamp"], "2023-11-14T22:13:20.000000123Z")
        self.assertEqual(encoder_threads, [journal._worker, journal._worker])

    def test_inference_record_references_exact_images_in_model_input_order(self):
        journal = self.journal()
        images = (b"\xff\xd8front-image\xff\xd9", b"\xff\xd8side-image\xff\xd9")
        waypoints = [[i / 10, 0, 0] for i in range(1, 11)]
        self.assertTrue(safe_emit_with_images(journal, "lightnav.inference.finished", images,
                                             attempt_id="a1", waypoints=waypoints, camera_sources=["front", "side"]))
        self.assertTrue(journal.close())
        row, = records(self.root)
        self.assertEqual(row["attempt_id"], "a1")
        self.assertEqual(row["waypoints"], waypoints)
        self.assertEqual(row["image_archive_status"], "saved")
        paths = [Path(name) for name in row["image_paths"]]
        self.assertTrue(all(not path.is_absolute() for path in paths))
        self.assertEqual(tuple((self.root / path).read_bytes() for path in paths), images)
        if os.name == "posix":
            self.assertTrue(all((self.root / path).stat().st_mode & 0o777 == 0o600 for path in paths))

    def test_active_image_group_counts_towards_byte_budget_without_blocking_metadata(self):
        journal = self.journal(max_queued_image_bytes=8)
        entered, release = threading.Event(), threading.Event()
        save = journal._save_images

        def blocked_save(directory, images, mime_types):
            self.assertIs(images, first)
            self.assertIs(threading.current_thread(), journal._worker)
            entered.set()
            release.wait(2)
            save(directory, images, mime_types)

        first = (b"first",)
        with patch.object(journal, "_save_images", side_effect=blocked_save):
            try:
                self.assertTrue(journal.emit_with_images("first", first, attempt_id="a1"))
                self.assertTrue(entered.wait(1))
                started = time.monotonic()
                self.assertTrue(journal.emit_with_images("second", (b"next",), attempt_id="a2", waypoints=[[1, 0, 0]]))
                self.assertTrue(journal.emit("tracking"))
                self.assertLess(time.monotonic() - started, .2)
                self.assertEqual(journal.status()["pending_image_bytes"], len(first[0]))
                self.assertEqual(journal.status()["dropped"], 1)
            finally:
                release.set()
            self.assertTrue(journal.close())
        rows = {row["event"]: row for row in records(self.root)}
        self.assertEqual(rows["first"]["image_archive_status"], "saved")
        self.assertEqual(rows["second"]["image_archive_status"], "queue_budget")
        self.assertEqual(rows["second"]["waypoints"], [[1, 0, 0]])
        self.assertNotIn("image_paths", rows["second"])
        self.assertIn("tracking", rows)
        self.assertEqual(journal.status()["pending_image_bytes"], 0)

    def test_image_write_failure_keeps_result_removes_partial_group_and_recovers(self):
        journal = self.journal()
        real_open = os.open

        def open_except_second_image(path, *args, **kwargs):
            if Path(path).name == "02.jpg":
                raise OSError("write failed")
            return real_open(path, *args, **kwargs)

        with patch.object(decision_journal.os, "open", side_effect=open_except_second_image):
            self.assertTrue(journal.emit_with_images("lost", (b"first", b"second"),
                                                     attempt_id="a1", waypoints=[[0, 1, 0]]))
            self.assertTrue(journal.emit_with_images("kept", (b"third",), attempt_id="a2"))
            self.assertTrue(journal.close())
        rows = {row["event"]: row for row in records(self.root)}
        self.assertEqual(rows["lost"]["image_archive_status"], "write_error")
        self.assertEqual(rows["lost"]["waypoints"], [[0, 1, 0]])
        self.assertNotIn("image_paths", rows["lost"])
        self.assertEqual(rows["lost"]["journal_health"]["write_errors"], 1)
        self.assertEqual(list(self.root.rglob("*.jpg")),
                         [self.root / rows["kept"]["image_paths"][0]])
        self.assertFalse(list(self.root.rglob(".pending-*")))

    def test_prunes_images_with_their_jsonl_part_and_preserves_other_streams(self):
        journal = self.journal(max_files=2, max_part_image_bytes=8)
        other = self.journal()
        self.assertTrue(other.emit_with_images("other", (b"other",), attempt_id="another"))
        self.assertTrue(other.close())
        for i in range(4):
            self.assertTrue(journal.emit_with_images("inference", (b"image",), attempt_id="attempt-" + str(i)))
        self.assertTrue(journal.close())
        logged = records(self.root)
        self.assertEqual({row["attempt_id"] for row in logged}, {"attempt-2", "attempt-3", "another"})
        self.assertEqual({path for path in self.root.rglob("*.jpg")},
                         {self.root / row["image_paths"][0] for row in logged})

    def test_bad_encoding_drops_one_event_and_worker_recovers(self):
        journal = self.journal()
        self.assertTrue(journal.emit("bad", invalid_unicode="\ud800"))
        self.assertTrue(journal.emit("kept"))
        self.assertTrue(journal.close())
        rows = records(self.root)
        self.assertEqual([row["event"] for row in rows if row["event"] != "journal_health"], ["kept"])
        report = next(row["journal_health"] for row in rows if "journal_health" in row)
        self.assertEqual(report["dropped"], 1)
        self.assertEqual(report["write_errors"], 0)
        self.assertEqual(report["last_error"], "UnicodeEncodeError")

    def test_worker_truncates_dense_unicode_to_correlation_fields(self):
        journal = self.journal()
        self.assertTrue(journal.emit("large", call_id="call-one", input_id="input-one", attempt_id="attempt-one",
                                     source="lightnav", result=["字" * 4096] * 8))
        self.assertTrue(journal.close())
        row = records(self.root)[0]
        self.assertEqual(row["call_id"], "call-one")
        self.assertEqual(row["input_id"], "input-one")
        self.assertEqual(row["attempt_id"], "attempt-one")
        self.assertEqual(row["source"], "lightnav")
        self.assertEqual(row["truncation_reason"], "event_byte_limit")
        self.assertNotIn("result", row)
        self.assertLessEqual(next(self.root.glob("*.jsonl")).stat().st_size, MAX_EVENT_BYTES)

    def test_queue_full_is_nonblocking_and_gap_is_persisted_after_recovery(self):
        journal = self.journal(max_queue=1)
        entered, release = threading.Event(), threading.Event()
        append = journal._append_line

        def blocked_append(line):
            entered.set()
            release.wait(2)
            append(line)

        self.addCleanup(release.set)
        with patch.object(journal, "_append_line", side_effect=blocked_append):
            self.assertTrue(journal.emit("one"))
            self.assertTrue(entered.wait(1))
            self.assertTrue(journal.emit("two"))
            start = time.monotonic()
            self.assertFalse(journal.emit("lost", command_id="not-a-command"))
            self.assertLess(time.monotonic() - start, .2)
            self.assertEqual(journal.status()["dropped"], 1)
            self.assertFalse(journal.close(timeout=.01))
            release.set()
            self.assertTrue(journal.close())
        rows = records(self.root)
        self.assertEqual([row["event"] for row in rows if row["event"] != "journal_health"], ["one", "two"])
        reports = [row["journal_health"] for row in rows if "journal_health" in row]
        self.assertTrue(any(report["gap"] and report["dropped"] == 1 for report in reports))

    def test_disk_failure_drops_only_events_and_recovers_health_without_new_event(self):
        journal = self.journal()
        fail, entered = threading.Event(), threading.Event()
        fail.set()
        append = journal._append_line

        def flaky_append(line):
            if fail.is_set():
                entered.set()
                raise OSError("disk unavailable")
            append(line)

        with patch.object(journal, "_append_line", side_effect=flaky_append):
            self.assertTrue(journal.emit("lost"))
            self.assertTrue(entered.wait(1))
            self.assertTrue(wait_until(lambda: journal.status()["write_errors"] > 0))
            fail.clear()
            self.assertTrue(wait_until(lambda: any(self.root.glob("*.jsonl"))))
            self.assertTrue(journal.close())
        health = [row["journal_health"] for row in records(self.root) if "journal_health" in row]
        self.assertTrue(health)
        self.assertEqual(health[-1]["dropped"], 1)
        self.assertGreaterEqual(health[-1]["write_errors"], 1)
        self.assertEqual(health[-1]["last_error"], "OSError")

    def test_partial_write_is_removed_before_next_complete_line(self):
        journal = self.journal()
        original = journal._append_line
        damaged = threading.Event()

        def partial_append(line):
            if not damaged.is_set():
                damaged.set()
                journal._part.path.write_bytes(line[:15])
                journal._part.repair_position = 0
                raise OSError("short write")
            original(line)

        with patch.object(journal, "_append_line", side_effect=partial_append):
            self.assertTrue(journal.emit("lost"))
            self.assertTrue(damaged.wait(1))
            self.assertTrue(journal.emit("kept", command_id="one"))
            self.assertTrue(journal.close())
        rows = records(self.root)
        self.assertEqual(rows[0]["event"], "kept")
        self.assertEqual(rows[0]["journal_health"]["dropped"], 1)

    def test_rotation_retains_only_configured_number_of_this_stream_files(self):
        journal = self.journal(max_bytes=900, max_files=3)
        for index in range(20):
            self.assertTrue(journal.emit("event", number=index, details="x" * 400))
        self.assertTrue(journal.close())
        files = sorted(self.root.glob("*.jsonl"))
        self.assertEqual(len(files), 3)
        self.assertTrue(all(path.stat().st_size <= 900 for path in files))
        self.assertEqual(records(self.root)[-1]["number"], 19)
        self.assertEqual(str(files[-1]), journal.status()["path"])
        if os.name == "posix":
            self.assertEqual(files[-1].stat().st_mode & 0o777, 0o600)

    def test_streams_do_not_rotate_or_mix_each_others_files(self):
        first = self.journal(max_bytes=400, max_files=1)
        second = self.journal(max_bytes=400, max_files=1)
        for journal in (first, second):
            journal.emit("first")
            journal.emit("last")
            self.assertTrue(journal.close())
        self.assertEqual(len(list(self.root.glob("*.jsonl"))), 2)
        self.assertEqual({row["stream_id"] for row in records(self.root)}, {first.stream_id, second.stream_id})

    def test_redaction_image_omission_bounds_and_references(self):
        journal = self.journal()
        self.assertTrue(journal.emit("tool.completed", call_id="one",
            arguments={"reason": "向南门前进", "authorization": "Bearer confidential", "api_key": "SECRET",
                       "observation_token": "public-view-binding", "access_token": "ACCESS-CREDENTIAL",
                       "refresh_token": "REFRESH-CREDENTIAL", "id_token": "ID-CREDENTIAL", "token": "GENERIC-CREDENTIAL"},
            result={"snapshot_id": "picture-1", "image_base64": "PIXELS" * 10000,
                    "images": [{"mime_type": "image/png", "data": "ENCODED-IMAGE"}],
                    "information_archive": {"record_path": "/test/image.json"}},
            reasoning="PRIVATE", extra="long" * 10000))
        self.assertTrue(journal.close())
        row = records(self.root)[0]
        text = json.dumps(row, ensure_ascii=False)
        for secret in ("confidential", "SECRET", "PRIVATE", "PIXELS", "ENCODED-IMAGE", "CREDENTIAL"):
            self.assertNotIn(secret, text)
        self.assertEqual(row["result"]["snapshot_id"], "picture-1")
        self.assertEqual(row["result"]["information_archive"]["record_path"], "/test/image.json")
        self.assertEqual(row["arguments"]["reason"], "向南门前进")
        self.assertEqual(row["arguments"]["observation_token"], "public-view-binding")
        self.assertTrue(row["truncated"])
        self.assertTrue(row["sanitization"]["omitted_fields"])
        self.assertLessEqual(next(self.root.glob("*.jsonl")).stat().st_size, MAX_EVENT_BYTES)

    def test_adversarial_values_are_bounded_and_do_not_call_repr(self):
        class Unprintable:
            def __str__(self):
                raise AssertionError("str must not run")
            def __repr__(self):
                raise AssertionError("repr must not run")

        journal = self.journal()
        cycle = {}
        cycle["self"] = cycle
        self.assertTrue(journal.emit("event", value={"type": Unprintable(), "object": Unprintable()},
            nonfinite=float("nan"), circular=cycle, large=1 << 10000,
            many=["字" * 4000 for _ in range(1000)], event_data=b"binary"))
        self.assertTrue(journal.close())
        rows = records(self.root)
        self.assertEqual(len(rows), 1)
        self.assertTrue(rows[0]["truncated"])
        self.assertLessEqual(next(self.root.glob("*.jsonl")).stat().st_size, MAX_EVENT_BYTES)

    def test_close_is_idempotent_rejects_late_events_and_safe_emit_is_harmless(self):
        journal = self.journal()
        journal.emit("last")
        self.assertTrue(journal.close())
        self.assertTrue(journal.close())
        self.assertFalse(journal.emit("late"))
        self.assertEqual(journal.status()["dropped"], 1)
        self.assertEqual([row["event"] for row in records(self.root)], ["last"])
        self.assertFalse(safe_emit(None, "event"))

        class Broken:
            def emit(self, *args, **kwargs):
                raise RuntimeError("unavailable")

        self.assertFalse(safe_emit(Broken(), "event"))

    def test_process_control_exceptions_are_not_swallowed(self):
        for error in (KeyboardInterrupt, SystemExit):
            class Interrupted:
                def emit(self, *args, **kwargs):
                    raise error()
            with self.assertRaises(error):
                safe_emit(Interrupted(), "event")


if __name__ == "__main__":
    unittest.main()
