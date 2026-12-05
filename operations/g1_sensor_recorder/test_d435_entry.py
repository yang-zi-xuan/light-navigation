"""Exercise the shell startup ordering with fake camera and controller commands."""

from contextlib import contextmanager
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ENTRY = Path(__file__).resolve().parents[2] / "hiking_deploy_g1/run_d435_cpp.sh"
OWNER = ENTRY.with_name("d435_controller_owner.py")


@unittest.skipUnless(sys.platform.startswith("linux"), "requires Linux process ownership and flock")
class D435EntryTests(unittest.TestCase):
    @contextmanager
    def entry_fixture(self, acquire_status=0, release_status=0, scheduler_status=0):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / "hiking_deploy_g1"
            root.mkdir()
            entry = root / "run_d435_cpp.sh"
            shutil.copyfile(ENTRY, entry)
            shutil.copyfile(OWNER, root / OWNER.name)
            scheduler = root.parent / "operations/cpu_scheduler"
            scheduler.mkdir(parents=True)
            (scheduler / "enroll.sh").write_text(
                "astra_cpu_enroll() {\n"
                '  printf "cpu:%s%s\\n" "$1" "$D435_TEST_LABEL" >> "$D435_TEST_LOG"\n'
                '  return "$D435_TEST_SCHEDULER"\n'
                "}\n"
            )
            (root / "setup_g1_foxy.sh").write_text(
                "python() {\n"
                '  [[ "$1" == */operations/g1_sensor_recorder/camera_control.py ]] || return 99\n'
                '  printf "%s%s\\n" "$2" "$D435_TEST_LABEL" >> "$D435_TEST_LOG"\n'
                '  if [[ "$2" == acquire ]]; then return "$D435_TEST_ACQUIRE"; fi\n'
                '  return "$D435_TEST_RELEASE"\n'
                "}\n"
            )
            controller = root / "instinct_onboard/cpp/build/g1_four_policies"
            controller.parent.mkdir(parents=True)
            config = root / "instinct_onboard/configs/g1_four_policies.yaml"
            config.parent.mkdir()
            config.touch()
            controller.write_text(
                '#!/usr/bin/env bash\n'
                'trap \'printf "stop%s\\n" "$D435_TEST_LABEL" >> "$D435_TEST_LOG"; exit 0\' TERM INT\n'
                'printf "control%s\\n" "$D435_TEST_LABEL" >> "$D435_TEST_LOG"\n'
                'if [[ "$D435_TEST_HOLD" == 1 ]]; then while :; do sleep .05; done; fi\n'
            )
            controller.chmod(0o755)
            log = root / "events"
            environment = dict(
                os.environ,
                D435_TEST_LOG=str(log),
                D435_TEST_ACQUIRE=str(acquire_status),
                D435_TEST_RELEASE=str(release_status),
                D435_TEST_SCHEDULER=str(scheduler_status),
                D435_TEST_LABEL="",
                D435_TEST_HOLD="0",
            )
            yield root, entry, controller, log, environment

    def run_entry(self, acquire_status=0, release_status=0, scheduler_status=0):
        with self.entry_fixture(acquire_status, release_status, scheduler_status) as fixture:
            _, entry, _, log, environment = fixture
            result = subprocess.run(
                ["bash", str(entry)],
                env=environment,
                text=True,
                capture_output=True,
                timeout=10,
            )
            return result, log.read_text().splitlines()

    @contextmanager
    def running(self, command, env):
        process = subprocess.Popen(command, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            yield process
        finally:
            if process.poll() is None:
                process.terminate()
            try:
                process.communicate(timeout=16)
            except subprocess.TimeoutExpired:
                process.kill()
                process.communicate(timeout=1)

    def wait_for_event(self, log, event):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if log.exists() and event in log.read_text().splitlines():
                return
            time.sleep(0.02)
        self.fail("No event " + event)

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


    def test_replacement_waits_for_previous_release(self):
        with self.entry_fixture() as fixture:
            _, entry, _, log, env = fixture
            command = ["bash", str(entry), "--nodryrun"]
            with self.running(command, dict(env, D435_TEST_LABEL=":old", D435_TEST_HOLD="1")) as old:
                self.wait_for_event(log, "control:old")
                replacement = subprocess.run(command, env=dict(env, D435_TEST_LABEL=":new"),
                                             capture_output=True, text=True, timeout=10)
                self.assertEqual(replacement.returncode, 0, replacement.stderr)
                old.wait(timeout=3)
            events = log.read_text().splitlines()
            self.assertLess(events.index("stop:old"), events.index("release:old"))
            self.assertLess(events.index("release:old"), events.index("acquire:new"))

    def test_dry_run_does_not_signal_existing_actuated_or_other_workspace_controller(self):
        with self.entry_fixture() as first, self.entry_fixture() as second:
            _, entry, _, log, env = first
            _, other_entry, _, other_log, other_env = second
            command = ["bash", str(entry)]
            live = dict(env, D435_TEST_LABEL=":live", D435_TEST_HOLD="1")
            other = dict(other_env, D435_TEST_LABEL=":other", D435_TEST_HOLD="1")
            with self.running(command + ["--nodryrun"], live) as current:
                with self.running(["bash", str(other_entry)], other) as unrelated:
                    self.wait_for_event(log, "control:live")
                    self.wait_for_event(other_log, "control:other")
                    dry_run = subprocess.run(command, env=dict(env, D435_TEST_LABEL=":dry"),
                                             capture_output=True, text=True, timeout=8)
                    self.assertEqual(dry_run.returncode, 0, dry_run.stderr)
                    self.assertIsNone(current.poll())
                    self.assertIsNone(unrelated.poll())

    def test_invalid_configuration_leaves_the_existing_controller_running(self):
        with self.entry_fixture() as fixture:
            root, entry, _, log, env = fixture
            command = ["bash", str(entry), "--nodryrun"]
            with self.running(command, dict(env, D435_TEST_LABEL=":old", D435_TEST_HOLD="1")) as old:
                self.wait_for_event(log, "control:old")
                result = subprocess.run(command + ["--config", str(root / "missing.yaml")],
                                        env=dict(env, D435_TEST_LABEL=":new"),
                                        capture_output=True, text=True, timeout=8)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIsNone(old.poll())
                self.assertNotIn("acquire:new", log.read_text().splitlines())

    def test_replacement_can_stop_an_unmanaged_native_controller(self):
        with self.entry_fixture() as fixture:
            root, entry, controller, log, env = fixture
            legacy_command = [str(controller), "--root", str(root), "--nodryrun"]
            legacy_env = dict(env, D435_TEST_LABEL=":legacy", D435_TEST_HOLD="1")
            with self.running(legacy_command, legacy_env) as old:
                self.wait_for_event(log, "control:legacy")
                replacement = subprocess.run(["bash", str(entry), "--nodryrun"],
                                             env=dict(env, D435_TEST_LABEL=":new"),
                                             capture_output=True, text=True, timeout=8)
                self.assertEqual(replacement.returncode, 0, replacement.stderr)
                old.wait(timeout=3)
            events = log.read_text().splitlines()
            self.assertLess(events.index("stop:legacy"), events.index("acquire:new"))


if __name__ == "__main__":
    unittest.main()
