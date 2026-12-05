"""Exercise the shell startup ordering with fake camera and controller commands."""

import os
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

ENTRY = Path(__file__).resolve().parents[2] / "hiking_deploy_g1/run_d435_cpp.sh"


class D435EntryTests(unittest.TestCase):
    def run_entry(self, acquire_status=0, release_status=0, scheduler_status=0):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "hiking_deploy_g1"
            root.mkdir()
            entry = root / "run_d435_cpp.sh"
            shutil.copyfile(ENTRY, entry)
            scheduler = root.parent / "operations/cpu_scheduler"
            scheduler.mkdir(parents=True)
            (scheduler / "enroll.sh").write_text(
                "astra_cpu_enroll() {\n"
                '  printf "cpu:%s\\n" "$1" >> "$D435_TEST_LOG"\n'
                '  return "$D435_TEST_SCHEDULER"\n'
                "}\n"
            )
            (root / "setup_g1_foxy.sh").write_text(
                "python() {\n"
                '  [[ "$1" == */operations/g1_sensor_recorder/camera_control.py ]] || return 99\n'
                '  printf "%s\\n" "$2" >> "$D435_TEST_LOG"\n'
                '  if [[ "$2" == acquire ]]; then return "$D435_TEST_ACQUIRE"; fi\n'
                '  return "$D435_TEST_RELEASE"\n'
                "}\n"
            )
            controller = root / "instinct_onboard/cpp/build/g1_four_policies"
            controller.parent.mkdir(parents=True)
            controller.write_text('#!/usr/bin/env bash\nprintf "control\\n" >> "$D435_TEST_LOG"\n')
            controller.chmod(0o755)
            log = root / "events"
            environment = dict(
                os.environ,
                D435_TEST_LOG=str(log),
                D435_TEST_ACQUIRE=str(acquire_status),
                D435_TEST_RELEASE=str(release_status),
                D435_TEST_SCHEDULER=str(scheduler_status),
            )
            result = subprocess.run(
                ["bash", str(entry)],
                env=environment,
                text=True,
                capture_output=True,
                timeout=10,
            )
            return result, log.read_text().splitlines()

    def test_controller_only_runs_after_camera_acquisition(self):
        result, events = self.run_entry()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(events, ["cpu:control", "acquire", "control", "release"])

    def test_scheduler_failure_prevents_camera_and_controller_side_effects(self):
        result, events = self.run_entry(scheduler_status=71)
        self.assertEqual(result.returncode, 71)
        self.assertEqual(events, ["cpu:control"])

    def test_camera_failure_prevents_controller_start(self):
        result, events = self.run_entry(acquire_status=42)
        self.assertEqual(result.returncode, 42)
        self.assertEqual(events, ["cpu:control", "acquire", "release"])

    def test_cleanup_failure_does_not_replace_the_original_startup_error(self):
        result, events = self.run_entry(acquire_status=42, release_status=13)
        self.assertEqual(result.returncode, 42)
        self.assertEqual(events, ["cpu:control", "acquire", "release"])
        self.assertIn("shared_camera.log", result.stderr)

    def test_cleanup_failure_after_normal_exit_is_reported(self):
        result, events = self.run_entry(release_status=13)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(events, ["cpu:control", "acquire", "control", "release"])


if __name__ == "__main__":
    unittest.main()
