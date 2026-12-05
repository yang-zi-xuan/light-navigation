"""Task-directory identity, restart recovery and nonblocking allocation; no devices."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

from agent_harness import archive_directories as module
from agent_harness.archive_directories import _atomic_write


# 2026-11-05 00:00:00 UTC, with a fractional second that must not enter the name.
FIRST_NS = 1793836800123456789
FIRST_NAME = "2026-11-05_08-00-00"


class ArchiveDirectoriesTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name) / "archive"

    def in_new_process(self, task_id, now_ns):
        script = """
import json
import sys
from unittest.mock import patch
from agent_harness import archive_directories as module

with patch.object(module.time, 'time_ns', return_value=int(sys.argv[3])):
    directories = module.ArchiveDirectories(sys.argv[1])
    print(json.dumps(str(directories.directory_for(sys.argv[2]))))
"""
        environment = os.environ.copy()
        import_root = str(Path(__file__).resolve().parents[1])
        environment["PYTHONPATH"] = os.pathsep.join(
            part for part in (import_root, environment.get("PYTHONPATH", "")) if part
        )
        environment["PYTHONDONTWRITEBYTECODE"] = "1"
        environment["TZ"] = "UTC"
        completed = subprocess.run(
            [sys.executable, "-c", script, str(self.root), task_id, str(now_ns)],
            env=environment, capture_output=True, text=True, timeout=10,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)
        return Path(json.loads(completed.stdout))

    def test_fixed_clock_uses_beijing_time_even_when_process_timezone_is_utc(self):
        directory = self.in_new_process("北京时区任务", FIRST_NS)
        self.assertEqual(directory, self.root / FIRST_NAME)
        self.assertFalse(self.root.exists())

    def test_same_second_tasks_are_unique_and_existing_task_keeps_its_first_time(self):
        directories = module.ArchiveDirectories(self.root)
        with patch.object(module.time, "time_ns", return_value=FIRST_NS):
            first = directories.directory_for("one")
            second = directories.directory_for("two")
            third = directories.directory_for("three")
        self.assertEqual(first, self.root / FIRST_NAME)
        self.assertEqual(second, self.root / (FIRST_NAME + "_02"))
        self.assertEqual(third, self.root / (FIRST_NAME + "_03"))
        with patch.object(module.time, "time_ns", return_value=FIRST_NS + 86400 * 10**9):
            self.assertEqual(directories.directory_for("one"), first)
            self.assertEqual(directories.directory_for("two"), second)

    def test_persisted_identity_is_loaded_by_an_independent_process(self):
        task_id = "持久化任务/../library"
        directories = module.ArchiveDirectories(self.root)
        with patch.object(module.time, "time_ns", return_value=FIRST_NS):
            original = directories.directory_for(task_id)
        directories.persist(task_id, _atomic_write)
        identity_file = self.root / ".tasks" / (
            hashlib.sha256(task_id.encode("utf-8")).hexdigest() + ".task"
        )
        self.assertTrue(identity_file.is_file())
        restored = self.in_new_process(task_id, FIRST_NS + 86400 * 10**9)
        self.assertEqual(restored, original)

    def test_reloaded_assignment_reserves_its_same_second_name(self):
        directories = module.ArchiveDirectories(self.root)
        with patch.object(module.time, "time_ns", return_value=FIRST_NS):
            original = directories.directory_for("existing")
        directories.persist("existing", _atomic_write)
        other = self.in_new_process("new-task", FIRST_NS)
        self.assertEqual(original, self.root / FIRST_NAME)
        self.assertEqual(other, self.root / (FIRST_NAME + "_02"))

    def test_damaged_task_index_does_not_disable_unrelated_archives(self):
        index = self.root / ".tasks" / (hashlib.sha256(b"damaged").hexdigest() + ".task")
        index.parent.mkdir(parents=True)
        index.write_text("{broken", encoding="utf-8")
        directories = module.ArchiveDirectories(self.root)
        with self.assertRaises(ValueError):
            directories.directory_for("damaged")
        with patch.object(module.time, "time_ns", return_value=FIRST_NS):
            self.assertEqual(directories.directory_for("healthy"), self.root / FIRST_NAME)
        directories.persist("healthy", _atomic_write)
        self.assertEqual(self.in_new_process("healthy", FIRST_NS + 10**9), self.root / FIRST_NAME)
        self.assertEqual(index.read_text(encoding="utf-8"), "{broken")

    def test_conflicting_task_indices_cannot_merge_their_images(self):
        for task_id in ("one", "two"):
            index = self.root / ".tasks" / (hashlib.sha256(task_id.encode()).hexdigest() + ".task")
            _atomic_write(index, json.dumps({"version": 1, "task_id": task_id,
                                           "directory": FIRST_NAME}).encode())
        directories = module.ArchiveDirectories(self.root)
        for task_id in ("one", "two"):
            with self.assertRaises(ValueError):
                directories.directory_for(task_id)
        with patch.object(module.time, "time_ns", return_value=FIRST_NS):
            self.assertEqual(directories.directory_for("third"), self.root / (FIRST_NAME + "_02"))

    def test_existing_legacy_directory_is_kept(self):
        task_id = "legacy task"
        legacy_name = "legacy_task-" + hashlib.sha256(task_id.encode("utf-8")).hexdigest()[:10]
        legacy = self.root / legacy_name
        legacy.mkdir(parents=True)
        marker = legacy / "existing-record.txt"
        marker.write_bytes(b"keep this legacy record")
        directories = module.ArchiveDirectories(self.root)
        with patch.object(module.time, "time_ns", return_value=FIRST_NS):
            self.assertEqual(directories.directory_for(task_id), legacy)
        directories.persist(task_id, _atomic_write)
        self.assertEqual(self.in_new_process(task_id, FIRST_NS + 86400 * 10**9), legacy)
        self.assertEqual(marker.read_bytes(), b"keep this legacy record")

    def test_directory_allocation_does_not_write_to_the_filesystem(self):
        directories = module.ArchiveDirectories(self.root)
        with patch.object(module.time, "time_ns", return_value=FIRST_NS), \
                patch.object(Path, "mkdir", side_effect=AssertionError("allocation created a directory")), \
                patch.object(Path, "write_bytes", side_effect=AssertionError("allocation wrote bytes")), \
                patch.object(Path, "write_text", side_effect=AssertionError("allocation wrote text")), \
                patch("os.mkdir", side_effect=AssertionError("allocation called os.mkdir")):
            first = directories.directory_for("../../任务")
            second = directories.directory_for("another")
            self.assertEqual(directories.directory_for("../../任务"), first)
        self.assertIsInstance(first, Path)
        self.assertEqual(first.parent, self.root)
        self.assertEqual(second.parent, self.root)
        self.assertFalse(self.root.exists())

    def test_task_directories_shares_allocations_between_callers(self):
        one = module.task_directories(self.root)
        two = module.task_directories(str(self.root))
        self.assertIs(one, two)
        with patch.object(module.time, "time_ns", return_value=FIRST_NS):
            first = one.directory_for("one")
            self.assertEqual(two.directory_for("one"), first)
            self.assertEqual(two.directory_for("two"), self.root / (FIRST_NAME + "_02"))

    def test_slow_persistence_does_not_block_allocating_a_new_task(self):
        directories = module.ArchiveDirectories(self.root)
        with patch.object(module.time, "time_ns", return_value=FIRST_NS):
            directories.directory_for("persisting")
        writing = threading.Event()
        release = threading.Event()
        allocated = threading.Event()
        results, errors = [], []

        def slow_writer(path, content):
            writing.set()
            if not release.wait(5):
                raise TimeoutError("test did not release the persistence writer")
            _atomic_write(path, content)

        def persist():
            try:
                directories.persist("persisting", slow_writer)
            except BaseException as error:
                errors.append(error)

        def allocate():
            try:
                results.append(directories.directory_for("new-task"))
            except BaseException as error:
                errors.append(error)
            finally:
                allocated.set()

        writer = threading.Thread(target=persist, daemon=True)
        allocator = threading.Thread(target=allocate, daemon=True)
        writer.start()
        try:
            self.assertTrue(writing.wait(2), "persist did not call its writer")
            with patch.object(module.time, "time_ns", return_value=FIRST_NS):
                allocator.start()
                self.assertTrue(allocated.wait(1), "disk persistence blocked new task allocation")
                self.assertEqual(results, [self.root / (FIRST_NAME + "_02")])
        finally:
            release.set()
            writer.join(3)
            if allocator.ident is not None:
                allocator.join(3)
        self.assertFalse(writer.is_alive())
        self.assertFalse(allocator.is_alive())
        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
