"""Exercise the real shell entry with fake guard/ROS commands, never hardware."""
import json
import os
import signal
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import unittest


@unittest.skipUnless(Path('/proc/self/stat').exists() and shutil.which('bash'), 'requires Linux and bash')
class FusionStartupTests(unittest.TestCase):
    def sandbox_entry(self, name):
        source = Path(__file__).with_name(name).read_text()
        return (source.replace('/tmp/longan-lidar-fusion-${UID}.lock', str(self.root/'test.lock'))
                .replace('/proc/device-tree/serial-number', str(self.root/'serial-number'))
                .replace('/opt/ros/foxy/setup.bash', str(self.root/'ros.bash')))

    def install_pocket_fixture(self, sensor_root):
        install = sensor_root/'install'
        python = install/'test_python'
        ament = python/'ament_index_python'
        sensor = python/'sensor_hub'
        for package in (ament, sensor):
            package.mkdir(parents=True)
            (package/'__init__.py').touch()
        (install/'local_setup.bash').write_text(
            'export TEST_SENSOR_INSTALL="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"\n'
            'export PYTHONPATH="$TEST_SENSOR_INSTALL/test_python${PYTHONPATH:+:$PYTHONPATH}"\n')
        (ament/'packages.py').write_text(
            'import os\nfrom pathlib import Path\n'
            'def get_package_prefix(package):\n'
            '    return str(Path(os.environ["TEST_SENSOR_INSTALL"]) / package)\n')
        (sensor/'config.py').write_text(
            'import json\nfrom pathlib import Path\n'
            'def load_yaml(path):\n'
            '    return json.loads(Path(path).read_text())\n'
            'def active_streams(config):\n'
            '    return [name for name, stream in config["streams"].items() if stream["enabled"]]\n')
        (install/'sensor_hub_msgs').mkdir()
        executables = install/'sensor_hub/lib/sensor_hub'
        executables.mkdir(parents=True)
        configs = sensor_root/'sensor_hub/config'
        configs.mkdir(parents=True)
        for camera, config in (('pocket3', 'sensors_pocket3.yaml'),
                               ('pocket4', 'sensors_phone_pocket4.yaml')):
            executable = executables/(camera + '_node')
            executable.write_text('#!/bin/sh\nexit 0\n')
            executable.chmod(0o755)
            (configs/config).write_text(json.dumps({'streams': {camera + '_image': {'enabled': True}}}))

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='radar_startup_test_')
        self.root = Path(self.temporary.name) / 'lidar_navigation'
        self.root.mkdir()
        (self.root/'ros.bash').write_text('true\n')
        (self.root/'serial-number').touch()
        scheduler = self.root.parent/'cpu_scheduler'
        scheduler.mkdir()
        (scheduler/'enroll.sh').write_text(
            'astra_cpu_enroll() { [[ "$1" == radar || "$1" == control ]] || return 99; '
            'return "${TEST_SCHEDULER_RESULT:-0}"; }\n')
        spatial = self.root.parent/'spatial_memory/scripts'
        spatial.mkdir(parents=True)
        (spatial/'services.py').write_text(
            'import os, sys\nassert sys.argv[1:] in (["ensure"], ["ensure-radar"], ["check-observer"])\n'
            'with open(os.environ["TEST_EVENTS"], "a") as f: f.write("spatial-"+sys.argv[1]+"\\n")\n'
            'sys.exit(int(os.environ.get("TEST_SPATIAL_RESULT", "0")))\n')
        scripts = self.root/'scripts'
        scripts.mkdir()
        (self.root/'install').mkdir()
        binaries = self.root/'bin'
        binaries.mkdir()
        self.entry = scripts/'fusion_control.sh'
        self.entry.write_text(self.sandbox_entry('fusion_control.sh'))
        # The standalone owner invokes ros2cli in-process so the launch PID owns
        # its selection. Run the same fake ros2 executable in that interpreter.
        fake_cli = scripts/'ros2cli'
        fake_cli.mkdir()
        (fake_cli/'__init__.py').touch()
        (fake_cli/'cli.py').write_text(
            'import runpy, shutil, sys\n'
            'def main(*, argv):\n'
            '    sys.argv = ["ros2"] + argv\n'
            '    try: runpy.run_path(shutil.which("ros2"), run_name="__main__")\n'
            '    except SystemExit as e: return e.code\n')
        shutil.copy2(Path(__file__).with_name('fusion_pockets.sh'), scripts/'fusion_pockets.sh')
        shutil.copy2(Path(__file__).with_name('g1_process_lifecycle.py'), scripts/'g1_process_lifecycle.py')
        # Installation validation has separate fixtures; this suite exercises lifecycle only.
        (scripts/'check_navigation_install.py').write_text('import os, sys\nsys.exit(int(os.environ.get("TEST_INSTALL_RESULT", "0")))\n')
        (self.root/'dds.bash').write_text('true\n')
        sensor_root = self.root.parent/'zixuan.yang-dev'
        self.install_pocket_fixture(sensor_root)
        sensor_scripts = sensor_root/'sensor_hub/scripts'
        sensor_scripts.mkdir(parents=True)
        (sensor_scripts/'collection_process_guard.py').write_text(
            'import os, sys\n'
            'with open(os.environ["TEST_EVENTS"], "a") as stream:\n'
            '    stream.write("pocket-check " + " ".join(sys.argv[1:]) + "\\n")\n'
            'sys.exit(int(os.environ.get("TEST_POCKET_GUARD_RESULT", "0")))\n')
        (self.root/'install/setup.bash').write_text('export PATH="$TEST_BIN:$PATH"\n')
        (scripts/'build_g1_workspace.sh').write_text('echo build >> "$TEST_EVENTS"\n')
        (binaries/'tr').write_text('#!/usr/bin/env bash\nprintf \'%s\\n\' "${TEST_BOARD_SERIAL:-1421426022480}"\n')
        (scripts/'radar_process_guard.py').write_text(
            'import os, sys\nassert sys.argv[1:] == ["--check-only"]\n'
            'with open(os.environ["TEST_EVENTS"], "a") as log: log.write("guard\\n")\n'
            'print(os.environ.get("TEST_GUARD_CONFLICT", ""))\n'
            'sys.exit(int(os.environ.get("TEST_GUARD_RESULT", "0")))\n')
        (binaries/'ros2').write_text('''#!/usr/bin/python3
import os, signal, sys, time
from pathlib import Path
with open(os.environ['TEST_EVENTS'], 'a') as log: log.write('ros2 '+' '.join(sys.argv[1:])+' store='+os.environ.get('G1_QUEUE_STORE', '')+' controller='+os.environ.get('G1_CONTROLLER', '')+' end_effector='+os.environ.get('G1_END_EFFECTOR', '')+'\\n')
if sys.argv[1] == 'launch' and sys.argv[2] == 'navigation_bridge':
  # Actuator bridge companion: record its PID and run until stopped.
  with open(os.environ['TEST_BRIDGE'], 'a') as log: log.write(str(os.getpid())+' ')
  signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
  signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
  if os.environ.get('TEST_BRIDGE_EXIT'): sys.exit(int(os.environ['TEST_BRIDGE_EXIT']))
  while True: time.sleep(.05)
if sys.argv[1] == 'launch':
  expected_lio = os.environ.get('TEST_EXPECTED_LIO_CONFIG')
  if expected_lio:
    assert 'lio_config:='+expected_lio in sys.argv
  try: os.fstat(9)
  except OSError: pass
  else: raise RuntimeError('launch inherited startup lock')
  launched = Path(os.environ['TEST_LAUNCHED'])
  marker = launched.with_suffix('.new')
  marker.write_text(str(os.getpid()))
  marker.replace(launched)
  if os.environ.get('TEST_EXIT_CODE'): sys.exit(int(os.environ['TEST_EXIT_CODE']))
  if os.environ.get('TEST_IGNORE_SIGNALS'):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
  else:
    signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
  while not Path(os.environ['TEST_RELEASE']).exists(): time.sleep(.05)
  Path(os.environ['TEST_RELEASE']).unlink()
  sys.exit(7)
''')
        for path in binaries.iterdir():
            path.chmod(0o755)
        self.events = self.root/'events'
        self.release = self.root/'release'
        self.launched = self.root/'launched'
        self.bridge = self.root/'bridge'
        self.env = dict(os.environ, HOME=str(self.root), TEST_ROOT=str(self.root), TEST_BIN=str(binaries), TEST_EVENTS=str(self.events),
                        TEST_LAUNCHED=str(self.launched), TEST_RELEASE=str(self.release), TEST_BRIDGE=str(self.bridge),
                        G1_DDS_SETUP=str(self.root/'dds.bash'), G1_ROS_DOMAIN_ID='185',
                        XDG_RUNTIME_DIR=str(self.root))
        self.child = None

    def tearDown(self):
        if self.child:
            try:
                self.run_entry('shutdown')
                self.child.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.communicate()
        self.temporary.cleanup()

    def run_entry(self, *args, **environment):
        return subprocess.run(['bash', str(self.entry), *args], env=dict(self.env, **environment),
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=12)

    def launch(self, *args, **environment):
        self.launched.unlink(missing_ok=True)
        self.child = subprocess.Popen(['bash', str(self.entry), 'start', *args],
                                     env=dict(self.env, **environment), stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, text=True)
        deadline = time.monotonic()+5
        while not self.launched.exists() and time.monotonic()<deadline:
            if self.child.poll() is not None:
                self.fail('startup exited: '+str(self.child.communicate()))
            time.sleep(.02)
        self.assertTrue(self.launched.exists())
        return int(self.launched.read_text())


    def test_other_board_starts_localization_without_spatial(self):
        self.launch('--no-actuate', TEST_BOARD_SERIAL='1424325092443')
        self.assertIn('ros2 launch g1_navigation_bringup', self.events.read_text())
        self.assertNotIn('spatial-', self.events.read_text())
        self.assertEqual(self.run_entry('shutdown').returncode, 0)
        self.child.communicate(timeout=5)

    def test_owned_lio_reuse_keeps_full_observer_without_takeover(self):
        import fcntl
        directory = self.root/'.cache/g1-debug-locks'
        directory.mkdir(parents=True)
        owned_lio = (directory/'localization.lock').open('w')
        self.addCleanup(owned_lio.close)
        fcntl.flock(owned_lio, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.launch('--no-actuate', '--reuse-owned-lio')
        events = self.events.read_text()
        self.assertIn('spatial-check-observer', events)
        self.assertIn('spatial-ensure', events)
        self.assertIn('localization:=false', events)
        self.assertNotIn('console:=', events)
        self.assertNotIn('guard\n', events)
        self.assertEqual(self.run_entry('shutdown').returncode, 0)
        self.child.communicate(timeout=5)

    def test_owned_lio_reuse_never_enables_motion_or_ignores_conflicts(self):
        self.assertEqual(self.run_entry('start', '--actuate', '--reuse-owned-lio').returncode, 2)
        self.assertFalse(self.events.exists())
        result = self.run_entry('start', '--no-actuate', '--reuse-owned-lio', TEST_SPATIAL_RESULT='1')
        self.assertEqual(result.returncode, 1)
        self.assertNotIn('guard\n', self.events.read_text())
        self.assertFalse(self.launched.exists())

    def test_explicit_pocket_flags_start_only_selected_cameras(self):
        first = self.launch('--no-actuate', '--pocket3')
        self.assertIn('pocket3_config:=', self.events.read_text())
        self.assertNotIn('pocket4_config:=', self.events.read_text())
        self.assertLess(self.events.read_text().index('pocket-check '),
                        self.events.read_text().index('guard\n'))
        self.assertEqual(self.run_entry('shutdown').returncode, 0)
        self.child.communicate(timeout=5)
        self.assertEqual(self.child.returncode, 0)
        self.events.unlink()
        second = self.launch('--no-actuate', '--pocket3', '--pocket4')
        self.assertNotEqual(first, second)
        events = self.events.read_text()
        self.assertIn('pocket3_config:=', events)
        self.assertIn('pocket4_config:=', events)
        self.assertNotIn('launch navigation_bridge', events)

    def test_pocket_conflict_leaves_healthy_fusion_running(self):
        first_pid = self.launch('--no-actuate')
        result = self.run_entry('restart', '--no-actuate', '--pocket4', TEST_POCKET_GUARD_RESULT='1')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(int(self.launched.read_text()), first_pid)
        self.assertIsNone(self.child.poll())
        self.assertEqual(self.events.read_text().splitlines().count('guard'), 1)

    def test_duplicate_pocket_flag_is_rejected_before_startup(self):
        self.assertEqual(self.run_entry('start', '--pocket4', '--pocket4').returncode, 2)
        self.assertFalse(self.events.exists())

    def test_parallel_start_transaction_is_not_allowed_to_cleanup(self):
        import fcntl
        locks = self.root/'.cache/g1-debug-locks'
        locks.mkdir(parents=True)
        with (locks/'takeover.lock').open('w') as holder:
            fcntl.flock(holder, fcntl.LOCK_EX | fcntl.LOCK_NB)
            result = self.run_entry('start')
            self.assertEqual(result.returncode, 73)
            self.assertFalse(self.events.exists())
            self.assertFalse(self.launched.exists())

    def test_crash_restarts_whole_launch_and_explicit_stop_cancels_retry(self):
        first = self.launch()
        os.kill(first, signal.SIGKILL)
        deadline = time.monotonic()+6
        while int(self.launched.read_text()) == first and time.monotonic()<deadline:
            time.sleep(.02)
        second = int(self.launched.read_text())
        self.assertNotEqual(first, second)
        self.assertEqual(self.run_entry('shutdown').returncode, 0)
        self.assertEqual(self.child.wait(timeout=5), 0)
        self.assertFalse((self.root/'runtime/process_owner.json').exists())
        self.assertEqual(sum(line.startswith('ros2 launch g1_navigation_bringup') for line in self.events.read_text().splitlines()), 2)

    def bridge_pids(self):
        return [int(line) for line in self.bridge.read_text().split()] if self.bridge.exists() else []

    def wait_for_bridge(self):
        deadline = time.monotonic()+5
        while not self.bridge_pids() and time.monotonic()<deadline:
            time.sleep(.02)
        pids = self.bridge_pids()
        self.assertTrue(pids, 'the actuator bridge did not start')
        return pids

    def test_actuator_bridge_survives_lidar_restart_and_stops_with_the_owner(self):
        first = self.launch('--actuate')
        bridge = self.wait_for_bridge()
        self.assertEqual(len(bridge), 1, 'the actuator bridge was not started as a companion')
        self.assertIn('ros2 launch navigation_bridge navigation_bridge.launch.py fusion_mode:=true', self.events.read_text())
        os.kill(first, signal.SIGKILL)
        deadline = time.monotonic()+6
        while int(self.launched.read_text()) == first and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertNotEqual(int(self.launched.read_text()), first, 'the lidar tree was not restarted')
        self.assertEqual(self.bridge_pids(), bridge, 'a lidar restart restarted the actuator bridge')
        self.assertTrue((Path('/proc')/str(bridge[0])).exists(), 'the actuator bridge died with the lidar tree')
        # The companion is restarted on its own when it exits.
        os.kill(bridge[0], signal.SIGKILL)
        deadline = time.monotonic()+6
        while len(self.bridge_pids()) < 2 and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertEqual(len(self.bridge_pids()), 2, 'a crashed actuator bridge was not restarted')
        self.assertEqual(int(self.launched.read_text()), int(self.launched.read_text()))
        self.assertEqual(self.run_entry('shutdown').returncode, 0)
        self.assertEqual(self.child.wait(timeout=5), 0)
        for pid in self.bridge_pids():
            stat = Path('/proc')/str(pid)/'stat'
            self.assertTrue(not stat.exists() or stat.read_text().rpartition(')')[2].split()[0] == 'Z',
                            'shutdown left the actuator bridge running')

    def test_observation_mode_starts_no_actuator_bridge(self):
        self.launch('--no-actuate')
        time.sleep(.5)
        self.assertEqual(self.bridge_pids(), [])
        self.assertNotIn('navigation_bridge.launch.py', self.events.read_text())


    def test_stopped_uncooperative_child_is_killed_and_lock_reusable(self):
        first = self.launch(TEST_IGNORE_SIGNALS='1')
        os.kill(first, signal.SIGSTOP)
        before = time.monotonic()
        result = self.run_entry('shutdown')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertLess(time.monotonic()-before, 7)
        self.child.communicate(timeout=2)
        self.launched.unlink()
        second = self.launch()
        self.assertNotEqual(first, second)

    def test_failed_conflict_check_prevents_ros_launch(self):
        result = self.run_entry('start', TEST_GUARD_RESULT='1')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.events.read_text().splitlines(), ['guard'])
        self.assertFalse(self.launched.exists())

    def test_incomplete_install_exits_before_locks_cleanup_or_retry(self):
        result = self.run_entry('start', TEST_INSTALL_RESULT='1')
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(self.events.exists())
        self.assertFalse(self.launched.exists())
        self.assertFalse((self.root/'.cache/g1-debug-locks').exists())
        self.assertFalse((self.root/'runtime/process_owner.json').exists())

    def test_ownership_exit_is_returned_without_retry(self):
        result = self.run_entry('start', TEST_EXIT_CODE='73')
        self.assertEqual(result.returncode, 73, result.stderr)
        self.assertIn('automatic retry cancelled', result.stdout)
        self.assertEqual(sum(line.startswith('ros2 launch g1_navigation_bringup') for line in self.events.read_text().splitlines()), 1)
        self.assertFalse((self.root/'runtime/process_owner.json').exists())

    def test_invalid_restart_keeps_existing_owner_running(self):
        first = self.launch()
        for arguments, environment in ((('restart', '--bad'), {}),
                                       (('restart',), {'G1_ROS_DOMAIN_ID':'233'}),
                                       (('restart',), {'G1_ROS_DOMAIN_ID':'bad'})):
            with self.subTest(arguments=arguments, environment=environment):
                result = self.run_entry(*arguments, **environment)
                self.assertEqual(result.returncode, 2)
                self.assertIsNone(self.child.poll())
                self.assertEqual(int(self.launched.read_text()), first)

    def test_unknown_component_lock_still_rejects_after_conflict_check(self):
        import fcntl
        locks = self.root/'.cache/g1-debug-locks'
        locks.mkdir(parents=True)
        for name in ('control', 'localization', 'navigation', 'bridge'):
            with self.subTest(name=name), (locks/(name+'.lock')).open('w') as holder:
                fcntl.flock(holder, fcntl.LOCK_EX | fcntl.LOCK_NB)
                result = self.run_entry('start', '--actuate')
                self.assertNotEqual(result.returncode, 0)
                self.assertEqual(self.events.read_text().splitlines()[-1], 'guard')
                self.assertFalse(self.launched.exists())

    def test_failed_restart_preflight_keeps_existing_instance(self):
        first_pid = self.launch('--actuate')
        self.wait_for_bridge()
        first_events = self.events.read_text()
        for environment in ({'TEST_INSTALL_RESULT':'1'}, {'TEST_SCHEDULER_RESULT':'71'}):
            with self.subTest(environment=environment):
                result = self.run_entry('restart', **environment)
                self.assertNotEqual(result.returncode, 0)
                self.assertIsNone(self.child.poll())
                self.assertEqual(self.launched.read_text(), str(first_pid))
                self.assertEqual(self.events.read_text(), first_events)

    def test_non_start_actions_do_not_cleanup(self):
        for action in ('build', 'pause', 'resume', 'status'):
            result = self.run_entry(action)
            self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn('guard', self.events.read_text().splitlines())

    def test_invalid_start_arguments_do_not_cleanup(self):
        for args in (('start', '--bad'), ('start', '--actuate', 'unexpected'),
                     ('start', '--actuate', '--no-actuate'), ('start', '--controller'),
                     ('start', '--controller', 'vendor'), ('start', '--end-effector', 'gripper'),
                     ('start', '--controller', 'sonic', '--no-dry-run'),
                     ('restart', '--no-dry-run', '--controller', 'sonic', '--no-actuate'),
                     ('start', '--actuate', '--no-dry-run'),
                     ('start', '--controller', 'official', '--actuate', '--no-dry-run'),
                     # Observation mode starts no actuator outlet, so there is no controller to choose.
                     ('start', '--no-actuate', '--controller', 'official')):
            with self.subTest(args=args):
                result = self.run_entry(*args)
                self.assertEqual(result.returncode, 2, result.stderr)
                self.assertIn('--controller custom', result.stderr)
        self.assertFalse(self.events.exists())
        self.assertFalse((self.root/'runtime/controller.json').exists())

    def test_no_arguments_selects_read_only_localization(self):
        self.launch()
        self.assertIn('actuate:=false', self.events.read_text())
        self.assertNotIn('navigation_bridge.launch.py', self.events.read_text())

    def test_lio_override_is_validated_and_passed_as_one_launch_argument(self):
        config = self.root / 'old board settings.yaml'
        result = self.run_entry('start', G1_LIO_CONFIG=str(config))
        self.assertEqual(result.returncode, 2, result.stderr)
        self.assertFalse(self.events.exists())

        config.write_text('{}')
        self.launch(G1_LIO_CONFIG=str(config), TEST_EXPECTED_LIO_CONFIG=str(config.resolve()))
        self.assertIn('lio_config:='+str(config), self.events.read_text())

    def test_old_process_conflict_preserves_existing_launch(self):
        before = self.launch()
        result = self.run_entry('start', '--actuate', TEST_GUARD_CONFLICT='PID=11 role=radar_node')
        self.assertEqual(result.returncode, 73)
        self.assertIn('PID=11', result.stderr)
        self.assertEqual(int(self.launched.read_text()), before)
        self.assertIsNone(self.child.poll())


if __name__ == '__main__':
    unittest.main()
