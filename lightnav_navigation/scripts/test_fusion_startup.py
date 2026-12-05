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
        return source.replace('/opt/ros/foxy/setup.bash', str(self.root/'ros.bash'))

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
        self.temporary = tempfile.TemporaryDirectory(prefix='lightnav_startup_test_')
        self.root = Path(self.temporary.name) / 'lightnav_navigation'
        self.root.mkdir()
        (self.root/'ros.bash').write_text('true\n')
        scheduler = self.root.parent/'operations/cpu_scheduler'
        scheduler.mkdir(parents=True)
        (scheduler/'enroll.sh').write_text(
            'astra_cpu_enroll() { [[ "$1" == phone || "$1" == control ]] || return 99; '
            'return "${TEST_SCHEDULER_RESULT:-0}"; }\n')
        scripts = self.root/'scripts'
        scripts.mkdir()
        (self.root/'install').mkdir()
        binaries = self.root/'bin'
        binaries.mkdir()
        self.entry = scripts/'fusion_control.sh'
        self.entry.write_text(self.sandbox_entry('fusion_control.sh'))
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
        (scripts/'motion_process_guard.py').write_text(
            'import json, os, sys\nfrom pathlib import Path\nassert sys.argv[1:] == []\n'
            'with open(os.environ["TEST_EVENTS"], "a") as log: log.write("guard\\n")\n'
            'if os.environ.get("TEST_GUARD_REPORT_OWNED"):\n'
            '    path = Path(os.environ["TEST_ROOT"]) / "runtime/process_owner.json"\n'
            '    if path.is_file():\n'
            '        state = json.loads(path.read_text())\n'
            '        for key in ("launch_pid", "companion_pid"):\n'
            '            if key in state: print("PID={} domain=185 executable=ros2".format(state[key]))\n'
            'print(os.environ.get("TEST_GUARD_CONFLICT", ""))\n'
            'sys.exit(int(os.environ.get("TEST_GUARD_RESULT", "0")))\n')
        (binaries/'ros2').write_text('''#!/usr/bin/python3
import os, signal, sys, time
from pathlib import Path
with open(os.environ['TEST_EVENTS'], 'a') as log: log.write('ros2 '+' '.join(sys.argv[1:])+'\\n')
if sys.argv[1] == 'launch' and sys.argv[2] == 'navigation_bridge':
  # Actuator bridge companion: record its PID and run until stopped.
  with open(os.environ['TEST_BRIDGE'], 'a') as log: log.write(str(os.getpid())+' ')
  signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
  signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
  if os.environ.get('TEST_BRIDGE_EXIT'): sys.exit(int(os.environ['TEST_BRIDGE_EXIT']))
  while True: time.sleep(.05)
if sys.argv[1] == 'launch':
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

    def launch(self, *args, action='start', **environment):
        args = args or ("--actuate",)
        self.launched.unlink(missing_ok=True)
        self.child = subprocess.Popen(['bash', str(self.entry), action, *args],
                                     env=dict(self.env, **environment), stdout=subprocess.PIPE,
                                     stderr=subprocess.PIPE, text=True)
        deadline = time.monotonic()+5
        while not self.launched.exists() and time.monotonic()<deadline:
            if self.child.poll() is not None:
                self.fail('startup exited: '+str(self.child.communicate()))
            time.sleep(.02)
        self.assertTrue(self.launched.exists())
        return int(self.launched.read_text())

    def test_explicit_pocket_flags_start_only_selected_cameras(self):
        first = self.launch('--no-actuate', '--pocket3')
        self.assertIn('pocket3_config:=', self.events.read_text())
        self.assertNotIn('pocket4_config:=', self.events.read_text())
        self.assertIn('pocket-check ', self.events.read_text())
        self.assertNotIn('guard\n', self.events.read_text())
        old_owner = self.child
        self.events.unlink()
        second = self.launch('--no-actuate', '--pocket3', '--pocket4')
        old_owner.communicate(timeout=5)
        self.assertEqual(old_owner.returncode, 0)
        self.assertNotEqual(first, second)
        events = self.events.read_text()
        self.assertIn('pocket3_config:=', events)
        self.assertIn('pocket4_config:=', events)
        self.assertNotIn('launch navigation_bridge', events)

    def test_pocket_conflict_leaves_healthy_fusion_running(self):
        first_pid = self.launch('--no-actuate', '--pocket3')
        result = self.run_entry('restart', '--no-actuate', '--pocket4', TEST_POCKET_GUARD_RESULT='1')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(int(self.launched.read_text()), first_pid)
        self.assertIsNone(self.child.poll())
        self.assertNotIn('guard', self.events.read_text().splitlines())

    def test_duplicate_pocket_flag_is_rejected_before_startup(self):
        self.assertEqual(self.run_entry('start', '--pocket4', '--pocket4').returncode, 2)
        self.assertFalse(self.events.exists())

    def test_parallel_start_transaction_is_not_allowed_to_cleanup(self):
        import fcntl
        first_pid = self.launch()
        self.wait_for_bridge()
        first_events = self.events.read_text()
        locks = self.root/'.cache/g1-debug-locks'
        with (locks/'takeover.lock').open('w') as holder:
            fcntl.flock(holder, fcntl.LOCK_EX)
            result = self.run_entry('start', '--actuate')
            self.assertEqual(result.returncode, 73)
            self.assertEqual(self.events.read_text(), first_events)
            self.assertEqual(int(self.launched.read_text()), first_pid)
            self.assertIsNone(self.child.poll())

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

    def test_start_replaces_a_live_owned_actuator_and_companion(self):
        first_pid = self.launch('--actuate')
        first_bridge, = self.wait_for_bridge()
        old_owner = self.child

        second_pid = self.launch('--actuate', TEST_GUARD_REPORT_OWNED='1')
        old_owner.communicate(timeout=5)
        self.assertEqual(old_owner.returncode, 0)
        self.assertNotEqual(first_pid, second_pid)
        status = self.run_entry('lifecycle-status')
        self.assertEqual(status.returncode, 0, status.stderr)
        state = json.loads(status.stdout)
        self.assertTrue(state['owner_alive'])
        self.assertEqual(state['launch_pid'], second_pid)
        self.assertNotEqual(state['companion_pid'], first_bridge)

    def test_camera_only_start_keeps_actuating_owner_and_restart_can_change_modes(self):
        first_pid = self.launch('--actuate')
        old_owner = self.child
        self.wait_for_registered_launch(first_pid)
        result = self.run_entry('start', '--no-actuate', '--pocket3')
        self.assertEqual(result.returncode, 73, result.stderr)
        self.assertIn('Pocket', result.stderr)
        self.assertIsNone(old_owner.poll())
        self.assertEqual(int(self.launched.read_text()), first_pid)

        second_pid = self.launch('--no-actuate', '--pocket3', action='restart')
        old_owner.communicate(timeout=5)
        self.assertEqual(old_owner.returncode, 0)
        self.assertNotEqual(first_pid, second_pid)
        state = self.wait_for_registered_launch(second_pid)
        self.assertNotIn('companion_token', state)

    def test_start_reclaims_orphaned_owned_executor_and_companion(self):
        first_pid = self.launch('--actuate')
        first_bridge, = self.wait_for_bridge()
        old_owner = self.child
        self.wait_for_registered_launch(first_pid)
        old_owner.kill()
        old_owner.wait(timeout=5)
        status = self.run_entry('lifecycle-status')
        self.assertEqual(status.returncode, 0, status.stderr)
        state = json.loads(status.stdout)
        self.assertEqual(state['phase'], 'orphaned')
        self.assertCountEqual(state['owned_pids'], [first_pid, first_bridge])

        result = self.run_entry('start', '--no-actuate', '--pocket4')
        self.assertEqual(result.returncode, 73, result.stderr)
        self.assertIn('Pocket', result.stderr)
        status = self.run_entry('lifecycle-status')
        self.assertEqual(status.returncode, 0, status.stderr)
        self.assertCountEqual(json.loads(status.stdout)['owned_pids'], [first_pid, first_bridge])

        second_pid = self.launch('--actuate', TEST_GUARD_REPORT_OWNED='1')
        old_owner.communicate(timeout=5)
        self.assertNotEqual(first_pid, second_pid)
        status = self.run_entry('lifecycle-status')
        self.assertEqual(status.returncode, 0, status.stderr)
        state = json.loads(status.stdout)
        self.assertTrue(state['owner_alive'])
        self.assertNotIn(first_pid, state['owned_pids'])
        self.assertNotIn(first_bridge, state['owned_pids'])

    def wait_for_registered_launch(self, launch_pid):
        deadline = time.monotonic()+5
        while time.monotonic() < deadline:
            status = self.run_entry('lifecycle-status')
            self.assertEqual(status.returncode, 0, status.stderr)
            state = json.loads(status.stdout)
            if state.get('launch_pid') == launch_pid:
                return state
            time.sleep(.02)
        self.fail('launch did not register')

    def test_actuator_bridge_survives_executor_restart_and_stops_with_the_owner(self):
        first = self.launch('--actuate')
        bridge = self.wait_for_bridge()
        self.assertEqual(len(bridge), 1, 'the actuator bridge was not started as a companion')
        self.assertIn('ros2 launch navigation_bridge navigation_bridge.launch.py fusion_mode:=true', self.events.read_text())
        os.kill(first, signal.SIGKILL)
        deadline = time.monotonic()+6
        while int(self.launched.read_text()) == first and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertNotEqual(int(self.launched.read_text()), first, 'the executor tree was not restarted')
        self.assertEqual(self.bridge_pids(), bridge, 'a executor restart restarted the actuator bridge')
        self.assertTrue((Path('/proc')/str(bridge[0])).exists(), 'the actuator bridge died with the executor tree')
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
        self.launch('--no-actuate', '--pocket3')
        time.sleep(.5)
        self.assertEqual(self.bridge_pids(), [])
        self.assertNotIn('navigation_bridge.launch.py', self.events.read_text())

    def test_stopped_uncooperative_child_is_killed_and_lock_reusable(self):
        first = self.launch('--no-actuate', '--pocket3', TEST_IGNORE_SIGNALS='1')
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
        result = self.run_entry('start', '--actuate', TEST_GUARD_RESULT='1')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.events.read_text().splitlines(), ['guard'])
        self.assertFalse(self.launched.exists())

    def test_incomplete_install_exits_before_locks_cleanup_or_retry(self):
        result = self.run_entry('start', '--actuate', TEST_INSTALL_RESULT='1')
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(self.events.exists())
        self.assertFalse(self.launched.exists())
        self.assertFalse((self.root/'.cache/g1-debug-locks').exists())
        self.assertFalse((self.root/'runtime/process_owner.json').exists())

    def test_ownership_exit_is_returned_without_retry(self):
        result = self.run_entry('start', '--actuate', TEST_EXIT_CODE='73')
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
        for name in ('control', 'navigation', 'bridge'):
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
                result = self.run_entry('restart', '--actuate', **environment)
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

    def test_default_start_does_not_start_an_actuator(self):
        result = self.run_entry()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(self.events.exists())
        self.assertFalse(self.launched.exists())

    def test_observation_only_start_is_a_noop_and_restart_stops_owned_motion(self):
        first_pid = self.launch('--actuate')
        self.wait_for_registered_launch(first_pid)
        self.assertEqual(self.run_entry('start', '--no-actuate').returncode, 0)
        self.assertIsNone(self.child.poll())
        self.assertEqual(int(self.launched.read_text()), first_pid)
        self.assertEqual(self.run_entry('restart', '--no-actuate').returncode, 0)
        self.child.communicate(timeout=5)
        self.assertEqual(self.child.returncode, 0)
        self.assertEqual(self.events.read_text().count('launch g1_navigation_bringup'), 1)

    def test_old_process_conflict_preserves_existing_launch(self):
        before = self.launch()
        result = self.run_entry('start', '--actuate', TEST_GUARD_REPORT_OWNED='1',
                                TEST_GUARD_CONFLICT='PID=11 executable=forward_path_tracking')
        self.assertEqual(result.returncode, 73)
        self.assertIn('PID=11', result.stderr)
        self.assertNotIn('PID={}'.format(before), result.stderr)
        self.assertEqual(int(self.launched.read_text()), before)
        self.assertIsNone(self.child.poll())


if __name__ == '__main__':
    unittest.main()
