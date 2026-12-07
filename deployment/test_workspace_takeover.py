import contextlib
import io
import os
import shlex
from dataclasses import replace
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import workspace_takeover as take


class WorkspaceTakeoverTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.legacy = Path(self.tmp.name).resolve()
        self.nav = str(self.legacy) + "/lidar_navigation"
        self.camera = str(self.legacy) + "/zixuan.yang-dev"

    def proc(self, *argv, cwd="", unit=""):
        return take.Process(99, 1, 3, argv, cwd, unit)

    def fusion(self, *settings):
        return self.proc("python3", self.nav + "/scripts/g1_process_lifecycle.py", "--run-owned",
                         self.nav, "--", "ros2", "launch", "g1_navigation_bringup", "fusion.launch.py", *settings)

    def test_owners_and_actuation(self):
        self.assertEqual(take.role(self.fusion("actuate:=false"), self.legacy), "fusion")
        for settings in [(), ("actuate:=true",), ("actuate:=false", "actuate:=true"),
                         ("actuate:=false", "sonic_takeover:=true")]:
            with self.subTest(settings=settings):
                self.assertEqual(take.role(self.fusion(*settings), self.legacy), "motor")
        f = self.fusion("actuate:=false")
        self.assertEqual(take.role(replace(f, argv=f.argv[:2] + ("--companion", "cmd") + f.argv[2:]), self.legacy), "motor")
        m = self.proc("python3", self.nav + "/scripts/run_sonic_motion.py", self.nav, "inspire_dfq")
        self.assertEqual(take.role(m, self.legacy), "motor")
        bridge = self.proc("./install/navigation_bridge/lib/navigation_bridge/navigation_bridge_node",
                           "--actuate", cwd=self.nav)
        self.assertEqual(take.role(bridge, self.legacy), "motor")
        exe = self.legacy / "sonic_g1/build/sonic_planner"
        self.assertEqual(take.role(self.proc(str(exe), "--release-motion"), self.legacy), "motor")

    def test_matching_cwd_is_insufficient(self):
        for argv in [("bash",), ("code", "python3", self.nav + "/scripts/run_sonic_motion.py"),
                     ("cmake", "--build", self.nav), ("adb", "fork-server", "server"),
                     ("python3", "/other/ros2", "launch", "sensor_hub", "sensor_hub.launch.py")]:
            self.assertEqual(take.role(self.proc(*argv, cwd=self.camera), self.legacy), "")

    @unittest.skipUnless(sys.platform == "linux", "requires symlink support")
    def test_known_alias_resolves_to_same_checkout(self):
        alias = self.legacy / "alias"
        alias.symlink_to(self.legacy, target_is_directory=True)
        self.assertEqual(take.role(self.proc("python3", str(alias / "lidar_navigation/scripts/run_sonic_motion.py")),
                                   self.legacy), "motor")

    @unittest.skipUnless(sys.platform == "linux", "requires symlink support")
    def test_symlink_installed_nodes_are_classified_after_resolution(self):
        nav = self.legacy / "lidar_navigation"
        for pkg, name, args, label in (
                ("point_lio_enhance", "point_lio_enhance_node", (), "worker"),
                ("navigation_bridge", "navigation_bridge_node", ("--actuate",), "motor")):
            real = nav / "build" / pkg / name
            real.parent.mkdir(parents=True)
            real.touch()
            installed = nav / "install" / pkg / "lib" / pkg / name
            installed.parent.mkdir(parents=True)
            installed.symlink_to(real)
            self.assertEqual(take.role(self.proc(str(installed), *args), self.legacy), label)

    def test_unrecognized_legacy_capture_unit_blocks_initial_preflight(self):
        def state(name):
            return {"ActiveState": "active" if name == "astra-phone-sensors.service" else "inactive"}
        with patch.object(take, "unit_state", side_effect=state), patch.object(Path, "iterdir", return_value=[]):
            units, owners, blockers = take.discover((self.legacy,))
        self.assertEqual((units, owners), ([], []))
        self.assertIn("astra-phone-sensors.service", blockers[0])

    @unittest.skipUnless(sys.platform == "linux", "requires flock")
    def test_legacy_locks_cover_the_transaction_and_preserve_the_old_files(self):
        import fcntl
        directory = self.legacy / ".cache/g1-debug-locks"
        directory.mkdir(parents=True)
        names = [directory / name for name in ("takeover.lock", "sonic-motion.lock")]
        for p in names:
            p.write_text("existing")
        with patch.object(Path, "home", return_value=self.legacy), names[0].open("rb") as fusion, names[1].open("rb") as sonic:
            fcntl.flock(fusion, fcntl.LOCK_EX)
            with self.assertRaisesRegex(ValueError, "接管"), take.takeover_lock():
                self.fail("entered a concurrent startup")
            fcntl.flock(fusion, fcntl.LOCK_UN)
            fcntl.flock(sonic, fcntl.LOCK_EX)
            with self.assertRaisesRegex(ValueError, "停稳"), take.takeover_lock():
                self.fail("entered while another motor controller held the lease")
            # The failed second acquisition has released the first.
            fcntl.flock(fusion, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.flock(fusion, fcntl.LOCK_UN)
            fcntl.flock(sonic, fcntl.LOCK_SH)
            with take.takeover_lock():
                with self.assertRaises(BlockingIOError):
                    fcntl.flock(fusion, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with self.assertRaises(BlockingIOError):
                    fcntl.flock(sonic, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.flock(sonic, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.assertEqual([p.read_text() for p in names], ["existing", "existing"])

    def test_known_ros_collector_requires_checkout_config_and_cwd(self):
        args = ("python3", take.ROS_CLI, "launch", "sensor_hub", "sensor_hub.launch.py")
        full = args + ("config:=" + str(self.legacy) + "/.runtime/camera.yaml",)
        self.assertEqual(take.role(self.proc(*full, cwd=self.camera), self.legacy), "camera")
        self.assertEqual(take.role(self.proc(*full, cwd="/other"), self.legacy), "")
        self.assertEqual(take.role(self.proc(*args, "config:=/other/a.yaml", cwd=self.camera), self.legacy), "")

    def test_unit_requires_the_configured_entry_and_arguments(self):
        sig = take.LEGACY_UNITS["astra-spatial-body.service"]
        parts = ["/usr/bin/python3", str(self.legacy / sig[0]), "run-body"]
        def state(parts):
            import shlex
            return {"ExecStart": "{ path=/usr/bin/python3 ; argv[]=" + shlex.join(parts) + " ; pid=42 }"}
        self.assertTrue(take.owns_unit(state(parts), self.legacy, sig))
        self.assertFalse(take.owns_unit(state([*parts, "--other"]), self.legacy, sig))
        self.assertFalse(take.owns_unit(state([parts[0], "/other/services.py", "run-body"]), self.legacy, sig))
        self.assertNotIn("astra-mid360s.service", take.LEGACY_UNITS)
        self.assertNotIn("astra-conversation-archive.service", take.LEGACY_UNITS)

    def test_preflight_before_any_stop(self):
        for dry in [False, True]:
            with patch("workspace_takeover.select_profile", return_value="g1-15"), \
                 patch("workspace_takeover.legacy_checkouts", return_value=(self.legacy,)), \
                 patch("workspace_takeover.discover", return_value=([("bridge.service", self.legacy)], [], ["active motor"])), \
                 patch("workspace_takeover.subprocess.run") as systemctl, \
                 patch("workspace_takeover.interrupt_owner") as interrupt, \
                 contextlib.redirect_stdout(io.StringIO()):
                if dry:
                    self.assertFalse(take.prepare_takeover(self.legacy, "g1-15", True))
                else:
                    with self.assertRaisesRegex(ValueError, "接管尚未开始"):
                        take.prepare_takeover(self.legacy, "g1-15")
                systemctl.assert_not_called()
                interrupt.assert_not_called()

    def test_graceful_shutdown_then_final_rescan(self):
        passive = self.fusion("actuate:=false")
        plan = ([("robot-navigation-bridge.service", self.legacy)], [("fusion", passive, self.legacy)], [])
        with patch("workspace_takeover.select_profile", return_value="g1-15"), \
             patch("workspace_takeover.legacy_checkouts", return_value=(self.legacy,)), \
             patch("workspace_takeover.discover", side_effect=[plan, plan, ([], [], [])]), \
             patch("workspace_takeover.subprocess.run") as systemctl, \
             patch("workspace_takeover.interrupt_owner") as interrupt, \
             contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(take.prepare_takeover(self.legacy, "g1-15"))
            systemctl.assert_called_once_with(["systemctl", "--user", "stop", "robot-navigation-bridge.service"], check=True, timeout=100)
            interrupt.assert_called_once_with(passive, "fusion", self.legacy)

    @unittest.skipUnless(sys.platform == "linux", "verify real Git metadata and owner UID")
    def test_registered_checkout_identity_and_nested_paths(self):
        main = self.legacy / "legacy"
        main.mkdir()
        def git(root, *args):
            subprocess.run(["git", "-c", "user.name=test", "-c", "user.email=test@localhost",
                            "-C", str(root), *args], check=True, capture_output=True)
        git(main, "init")
        for name in ("lidar_navigation/scripts/g1_process_lifecycle.py", "zixuan.yang-dev/sensor_hub/marker"):
            f = main / name
            f.parent.mkdir(parents=True)
            f.touch()
        git(main, "add", ".")
        git(main, "commit", "-m", "base")
        nested = main / ".runtime/test branch"
        active = self.legacy / "active"
        stale = self.legacy / "reused"
        for path in (nested, active, stale):
            git(main, "worktree", "add", "--detach", str(path), "HEAD")
        stale.rename(self.legacy / "moved")
        git(main, "clone", str(main), str(stale))
        self.assertEqual(take.legacy_checkouts(main, active), (nested, main))

    def test_motor_in_other_worktree_blocks_all_passive_owners(self):
        main = self.legacy
        child = main / ".runtime/replay"
        camera = self.proc("python3", take.ROS_CLI, "launch", "sensor_hub", "sensor_hub.launch.py",
                           "config:=" + str(main / "cfg"), cwd=self.camera)
        motor = replace(self.proc("python3", (child / "lidar_navigation/scripts/run_sonic_motion.py").as_posix()), pid=102)
        # Pretend a known same-name service is actually installed from the nested checkout.
        sig = take.LEGACY_UNITS["astra-spatial-body.service"]
        def state(name):
            if name != "astra-spatial-body.service":
                return {"ActiveState":"inactive"}
            return {"ActiveState":"active", "ExecStart":"{ path=/usr/bin/python3 ; argv[]=/usr/bin/python3 " +
                    shlex.quote(str(child / sig[0])) + " run-body ; pid=1 }"}
        table = {p.pid:p for p in (camera, motor)}
        with patch.object(take, "unit_state", side_effect=state), \
             patch.object(Path, "iterdir", return_value=[Path(str(pid)) for pid in table]), \
             patch.object(take, "process", side_effect=table.get), \
             patch.object(take, "legacy_checkouts", return_value=(child, main)), \
             patch.object(take, "select_profile", return_value="g1-15"), \
             patch.object(take.subprocess, "run") as stop, patch.object(take, "interrupt_owner") as signal_owner, \
             contextlib.redirect_stdout(io.StringIO()):
            units, owners, blockers = take.discover((child, main))
            self.assertEqual(units, [("astra-spatial-body.service",child)])
            self.assertEqual(owners, [("camera",camera,main)])
            self.assertIn("PID 102", blockers[0])
            with self.assertRaisesRegex(ValueError, "接管尚未开始"):
                take.prepare_takeover(self.legacy / "active", "g1-15")
            stop.assert_not_called()
            signal_owner.assert_not_called()

    @unittest.skipUnless(sys.platform == "linux", "requires Linux pidfd and procfs")
    def test_interrupt_signals_only_the_verified_generation(self):
        nav = Path(self.nav)
        entry = nav / "scripts/g1_process_lifecycle.py"
        entry.parent.mkdir(parents=True)
        ready = Path(self.tmp.name) / "ready"
        entry.write_text("import signal,time,pathlib,sys\n"
                         "signal.signal(signal.SIGINT, lambda *_:sys.exit(0))\n"
                         f"pathlib.Path({str(ready)!r}).touch()\n"
                         "time.sleep(30)\n")
        child = subprocess.Popen([sys.executable, str(entry), "--run-owned", str(nav), "--", "ros2",
                                  "launch", "g1_navigation_bringup", "fusion.launch.py", "actuate:=false"])
        try:
            deadline = time.monotonic() + 3
            while not ready.exists() and time.monotonic() < deadline:
                time.sleep(.02)
            self.assertTrue(ready.exists())
            p = take.process(child.pid)
            if p.user_unit:
                self.skipTest("isolated process is inside a system service")
            take.interrupt_owner(replace(p, start=p.start+1), "fusion", self.legacy)
            self.assertIsNone(child.poll())
            take.interrupt_owner(p, "fusion", self.legacy)
            self.assertEqual(child.wait(timeout=3), 0)
        finally:
            if child.poll() is None:
                child.terminate()
                child.wait(timeout=3)


if __name__ == "__main__":
    unittest.main()
