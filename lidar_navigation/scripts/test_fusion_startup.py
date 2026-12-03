"""Exercise the real shell entry with fake guard/ROS commands, never hardware."""
import os
import json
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
        shutil.copy2(Path(__file__).with_name('controller_selection.py'), scripts/'controller_selection.py')
        shutil.copy2(Path(__file__).with_name('run_sonic_motion.py'), scripts/'run_sonic_motion.py')
        shutil.copy2(Path(__file__).with_name('g1_arm_ctl.py'), scripts/'g1_arm_ctl.py')
        # Installation validation has separate fixtures; this suite exercises lifecycle only.
        (scripts/'check_navigation_install.py').write_text('import os, sys\nsys.exit(int(os.environ.get("TEST_INSTALL_RESULT", "0")))\n')
        # Console preflight has separate tests; never start a server in lifecycle fixtures.
        (scripts/'run_jiarun_console.sh').write_text(
            '#!/usr/bin/env bash\n[[ $# == 1 && ( "$1" == --check-only || "$1" == --check-config ) ]]\nexit "${TEST_CONSOLE_RESULT:-0}"\n')
        (self.root/'dds.bash').write_text('true\n')
        sensor_root = self.root.parent/'zixuan.yang-dev'
        (sensor_root/'install').mkdir(parents=True)
        (sensor_root/'install/local_setup.bash').write_text('true\n')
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
        (binaries/'python3').write_text('''#!/usr/bin/env bash
if [[ "$1" == - ]]; then cat >/dev/null; exit 0; fi
echo guard >> "$TEST_EVENTS"
[[ "${TEST_GUARD_RESULT:-0}" == 0 ]] || exit "$TEST_GUARD_RESULT"
/usr/bin/python3 "$TEST_ROOT/scripts/g1_process_lifecycle.py" --shutdown-owned "$TEST_ROOT"
''')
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

    def test_duplicate_start_replaces_old_instance_and_releases_transaction_lock(self):
        first_pid = self.launch('--no-actuate')
        first = self.child
        second_pid = self.launch('--actuate')
        self.assertNotEqual(first_pid, second_pid)
        self.assertEqual(first.communicate(timeout=2)[1], '')
        self.assertEqual(first.returncode, 0)
        self.assertIsNone(self.child.poll())
        self.assertEqual(self.events.read_text().splitlines().count('guard'), 2)
        self.assertEqual(self.events.read_text().splitlines().count('spatial-ensure'), 2)
        self.assertIn('actuate:=true', self.events.read_text())
        self.assertNotIn('pocket3_config:=', self.events.read_text())
        self.assertNotIn('pocket4_config:=', self.events.read_text())
        self.assertEqual(self.run_entry('shutdown').returncode, 0)
        self.assertEqual(self.child.wait(timeout=5), 0)

    def test_other_board_keeps_original_navigation_without_spatial(self):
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
        self.assertIn('console:=true', events)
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

    def test_start_discards_persisted_route_but_automatic_relaunch_keeps_it(self):
        store = self.root/'runtime/goal_queue.json'
        store.parent.mkdir(exist_ok=True)
        store.write_text('{"left_by": "an earlier run"}')
        (self.root/'runtime/goal_queue.json.tmp').write_text('')
        first = self.launch('--no-actuate')
        self.assertFalse(store.exists(), 'operator start resumed an earlier route')
        self.assertFalse((self.root/'runtime/goal_queue.json.tmp').exists())
        self.assertIn('store='+str(store), self.events.read_text())
        # The queue node persists while running; a crash relaunch must keep the file.
        store.write_text('{"route": "in progress"}')
        os.kill(first, signal.SIGKILL)
        deadline = time.monotonic()+6
        while int(self.launched.read_text()) == first and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertNotEqual(int(self.launched.read_text()), first)
        self.assertTrue(store.exists(), 'automatic relaunch discarded the persisted route')
        self.assertEqual(self.events.read_text().count('store='+str(store)), 2)
        self.assertEqual(self.run_entry('shutdown').returncode, 0)
        self.assertEqual(self.child.wait(timeout=5), 0)
        self.assertFalse(store.exists(), 'explicit shutdown kept the persisted route')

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

    def test_restart_defaults_to_sdk_bridge_and_keeps_terminal_output(self):
        self.launch('--no-actuate')
        old = self.child
        self.child = subprocess.Popen(['bash', str(self.entry), 'restart'], env=self.env,
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        deadline = time.monotonic()+6
        while 'actuate:=true' not in self.events.read_text() and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertIn('actuate:=true', self.events.read_text())
        stdout, stderr = old.communicate(timeout=2)
        self.assertIn('G1 stack launch PID', stdout)
        self.assertEqual(old.returncode, 0, stderr)

    def test_dead_owner_orphan_is_cleaned_before_next_launch(self):
        first = self.launch()
        self.child.kill()
        self.child.wait(timeout=2)
        # The child inherits stdout, but must not inherit the startup lock.
        self.child.stdout.close()
        self.child.stderr.close()
        self.launched.unlink()
        second = self.launch()
        self.assertNotEqual(first, second)
        stat = Path('/proc')/str(first)/'stat'
        self.assertTrue(not stat.exists() or stat.read_text().rpartition(')')[2].split()[0] == 'Z')

    def test_failed_cleanup_prevents_ros_launch(self):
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

    def test_unknown_component_lock_still_rejects_after_safe_cleanup(self):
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
        first_pid = self.launch()
        self.wait_for_bridge()
        first_events = self.events.read_text()
        for environment in ({'TEST_INSTALL_RESULT':'1'}, {'TEST_CONSOLE_RESULT':'1'},
                            {'TEST_SCHEDULER_RESULT':'71'}):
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
                self.assertIn('--controller custom|official', result.stderr)
        self.assertFalse(self.events.exists())
        self.assertFalse((self.root/'runtime/controller.json').exists())

    def test_arm_actions_need_no_ros_environment_and_report_a_missing_outlet(self):
        # install/setup.bash is what the other actions source; without it these still run.
        (self.root/'install/setup.bash').unlink()
        for action in ('arm-status', 'arm-release'):
            with self.subTest(action=action):
                result = self.run_entry(action)
                self.assertIn(result.returncode, (0, 1, 3), result.stderr)
                self.assertNotIn('请先构建本工作区', result.stderr)
        self.assertFalse(self.events.exists())

    def test_direct_arm_release_runs_the_arm_outlet_once_with_the_official_network_settings(self):
        result = self.run_entry('arm-release', '--direct')
        self.assertEqual(result.returncode, 1)
        self.assertIn('手臂出口尚未构建', result.stderr)
        share = self.root/'install/navigation_bridge/share/navigation_bridge/config'
        share.mkdir(parents=True)
        (share/'g1_arm_model.json').write_text('{}')
        (share/'navigation_bridge_official.yaml').write_text(
            '/**:\n  ros__parameters:\n    dds:\n      network_interface: eth9\n      domain_id: 42\n')
        node = self.root/'install/navigation_bridge/lib/navigation_bridge/g1_arm_sdk_node'
        node.parent.mkdir(parents=True)
        node.write_text('#!/usr/bin/env bash\necho "arm_node $*" >> "$TEST_EVENTS"\nexit 0\n')
        node.chmod(0o755)
        result = self.run_entry('arm-release', '--direct')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.events.read_text().splitlines(), [
            'arm_node --model ' + str(share/'g1_arm_model.json') +
            ' --interface eth9 --domain 42 --release-and-exit true'])
        for arguments in (('arm-release', '--force'), ('arm-release', '--direct', 'extra')):
            self.assertEqual(self.run_entry(*arguments).returncode, 2)

    def test_controller_probe_runs_the_outlet_read_only_with_the_official_network_settings(self):
        result = self.run_entry('controller-probe')
        self.assertEqual(result.returncode, 1)
        self.assertIn('官方运控出口尚未构建', result.stderr)
        share = self.root/'install/navigation_bridge/share/navigation_bridge/config'
        share.mkdir(parents=True)
        (share/'navigation_bridge_official.yaml').write_text(
            '/**:\n  ros__parameters:\n    dds:\n      network_interface: eth9\n      domain_id: 42\n')
        node = self.root/'install/navigation_bridge/lib/navigation_bridge/navigation_bridge_sdk_node'
        node.parent.mkdir(parents=True)
        node.write_text('#!/usr/bin/env bash\necho "probe $*" >> "$TEST_EVENTS"\nexit 0\n')
        node.chmod(0o755)
        self.assertEqual(self.run_entry('controller-probe').returncode, 0)
        self.assertEqual(self.run_entry('controller-probe', '12').returncode, 0)
        self.assertEqual(self.events.read_text().splitlines(), [
            'probe --probe-only true --probe-count 5 --interface eth9 --domain 42 --rpc-timeout 1.0',
            'probe --probe-only true --probe-count 12 --interface eth9 --domain 42 --rpc-timeout 1.0'])
        for arguments in (('controller-probe', 'many'), ('controller-probe', '5', 'extra')):
            self.assertEqual(self.run_entry(*arguments).returncode, 2)
        # Nothing but the probe ran: no cleanup of a running stack, no selection written.
        self.assertFalse((self.root/'runtime/controller.json').exists())

    def selection(self):
        return json.loads((self.root/'runtime/controller.json').read_text(encoding='utf-8'))

    def test_standalone_sonic_starts_one_motion_launch_and_owns_its_selection(self):
        (self.root/'sonic.json').write_text('{}')
        # A live launch should not run a second binary to validate a standing record.
        self.env.update(G1_SONIC_CONFIG=str(self.root), G1_SONIC_BIN='/bin/false',
                        G1_SONIC_QUALIFICATION='/missing/record.json', TEST_CONSOLE_RESULT='1')
        args = ['start', '--controller', 'sonic', '--actuate', '--no-dry-run']
        self.child = subprocess.Popen(['bash', str(self.entry), *args], env=self.env,
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            self.wait_for_bridge()
            selection = self.selection()
            self.assertEqual((selection['controller'], selection['owner_pid']), ('sonic', self.child.pid))
            events = self.events.read_text().splitlines()
            self.assertEqual(len(events), 1, events)
            self.assertIn('navigation_bridge.launch.py fusion_mode:=true sonic_takeover:=true', events[0])
            self.assertEqual(self.run_entry(*args).returncode, 73)
            self.assertEqual(self.run_entry('shutdown').returncode, 73)
            self.assertEqual(self.selection(), selection)
        finally:
            self.child.send_signal(signal.SIGINT)
            self.child.communicate(timeout=5)
        self.assertFalse((self.root/'runtime/controller.json').exists())
        failure = self.run_entry(*args, TEST_BRIDGE_EXIT='17')
        self.assertEqual(failure.returncode, 17, failure.stderr)
        self.assertEqual(len(self.events.read_text().splitlines()), 2)
        self.assertFalse((self.root/'runtime/controller.json').exists())

    def test_default_start_selects_the_custom_controller(self):
        self.launch('--actuate')
        stored = self.selection()
        self.assertEqual((stored['controller'], stored['end_effector'], stored['actuate']),
                         ('custom', 'rubber_hand', True))
        self.assertEqual(stored['owner_pid'], self.child.pid, 'the selection is not tied to the lifecycle owner')
        self.assertIn('controller=custom end_effector=rubber_hand', self.events.read_text())

    def test_official_controller_is_recorded_exported_to_both_trees_and_forgotten_on_exit(self):
        import importlib.util
        spec = importlib.util.spec_from_file_location('selection_probe', Path(__file__).with_name('controller_selection.py'))
        probe = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(probe)
        if probe.custom_controller_pids():
            self.skipTest('a real custom controller is running on this machine')
        first = self.launch('--actuate', '--controller', 'official', '--end-effector', 'dex3')
        self.wait_for_bridge()
        stored = self.selection()
        self.assertEqual((stored['controller'], stored['end_effector'], stored['actuate']), ('official', 'dex3', True))
        events = self.events.read_text().splitlines()
        for prefix in ('ros2 launch navigation_bridge', 'ros2 launch g1_navigation_bringup'):
            lines = [line for line in events if line.startswith(prefix)]
            self.assertTrue(lines and all(line.endswith('controller=official end_effector=dex3') for line in lines), lines)
        # An automatic relaunch of the lidar tree keeps the operator's selection.
        os.kill(first, signal.SIGKILL)
        deadline = time.monotonic()+6
        while int(self.launched.read_text()) == first and time.monotonic()<deadline:
            time.sleep(.02)
        self.assertNotEqual(int(self.launched.read_text()), first)
        relaunched = [line for line in self.events.read_text().splitlines()
                      if line.startswith('ros2 launch g1_navigation_bringup')]
        self.assertEqual(len(relaunched), 2)
        self.assertTrue(relaunched[-1].endswith('controller=official end_effector=dex3'))
        self.assertEqual(self.selection()['controller'], 'official')
        self.assertEqual(self.run_entry('shutdown').returncode, 0)
        self.assertEqual(self.child.wait(timeout=5), 0)
        self.assertFalse((self.root/'runtime/controller.json').exists(), 'shutdown kept the controller selection')

    def exercise_split_start(self, order):
        scripts = self.root/'scripts'
        radar = scripts/'sonic_radar.sh'
        radar.write_text(self.sandbox_entry(radar.name))
        shutil.copy2(Path(__file__).with_name('run_sonic_motion.py'), scripts/'run_sonic_motion.py')
        (scripts/'radar_process_guard.py').write_text(
            "import sys\nassert sys.argv[1:] == ['--check-split-radar']\n")
        (self.root.parent/'cpu_scheduler/enroll.sh').write_text(
            'astra_cpu_enroll() { [[ "$1" == control || "$1" == radar ]]; }\n')
        (self.root/'sonic.json').write_text('{}')
        env = dict(self.env, G1_SONIC_CONFIG=str(self.root), G1_SONIC_BIN='/bin/true')
        commands = {'radar': ['bash', str(radar), '--pocket3'],
                    'motion': ['bash', str(self.entry), 'start', '--controller', 'sonic', '--actuate', '--no-dry-run']}
        markers = {'radar': self.launched, 'motion': self.bridge}
        owners = {}
        try:
            for component in order:
                owners[component] = subprocess.Popen(commands[component], env=env, stdout=subprocess.PIPE,
                                                     stderr=subprocess.PIPE, text=True)
                deadline = time.monotonic()+8
                while not markers[component].exists() and time.monotonic()<deadline:
                    if owners[component].poll() is not None:
                        self.fail(str(owners[component].communicate()))
                    time.sleep(.02)
                self.assertTrue(markers[component].exists(), component+' did not start')
            self.assertEqual(self.selection()['owner_pid'], owners['motion'].pid)
            events = self.events.read_text()
            self.assertEqual(events.splitlines().count('spatial-ensure-radar'),
                             0 if self.env.get('TEST_BOARD_SERIAL') == '1424325092443' else 1)
            self.assertNotIn('spatial-ensure', events.splitlines())
            self.assertNotIn('run-lio', events)
            self.assertEqual(events.count('ros2 launch navigation_bridge '), 1)
            self.assertEqual(events.count('ros2 launch g1_navigation_bringup '), 1)
            self.assertIn('actuate:=false console:=true pocket3_config:=', events)
            self.assertNotIn('guard\n', events, 'destructive radar guard invoked')
            first, remaining = order
            owners[first].send_signal(signal.SIGINT)
            owners[first].communicate(timeout=6)
            self.assertEqual(owners[first].returncode, 0)
            self.assertIsNone(owners[remaining].poll())
            os.kill(int(markers[remaining].read_text().strip()), 0)
            self.assertEqual((self.root/'runtime/controller.json').exists(), remaining == 'motion')
        finally:
            for owner in owners.values():
                if owner.poll() is None:
                    owner.terminate()
                owner.communicate(timeout=8)

    def test_split_radar_can_start_and_stop_before_motion(self):
        self.exercise_split_start(('radar', 'motion'))

    def test_other_board_split_radar_preserves_original_behavior(self):
        self.env['TEST_BOARD_SERIAL'] = '1424325092443'
        self.exercise_split_start(('radar', 'motion'))

    def test_split_motion_can_start_and_stop_before_radar(self):
        self.exercise_split_start(('motion', 'radar'))

    def test_split_radar_checks_lio_conflicts_before_starting_services(self):
        import fcntl
        scripts = self.root/'scripts'
        radar = scripts/'sonic_radar.sh'
        radar.write_text(self.sandbox_entry(radar.name))
        guard = scripts/'radar_process_guard.py'
        guard.write_text('import sys\nsys.exit(73)\n')
        locks = self.root/'.cache/g1-debug-locks'
        locks.mkdir(parents=True)
        with (locks/'localization.lock').open('w') as holder:
            fcntl.flock(holder, fcntl.LOCK_EX | fcntl.LOCK_NB)
            result = subprocess.run(['bash', str(radar)], env=self.env, capture_output=True)
            self.assertEqual(result.returncode, 73)
        # An unlocked, independently started LIO is caught by the process guard.
        result = subprocess.run(['bash', str(radar)], env=self.env, capture_output=True)
        self.assertEqual(result.returncode, 73)
        self.assertFalse(self.events.exists())
        self.assertFalse(self.launched.exists())
        guard.write_text('pass\n')
        result = subprocess.run(['bash', str(radar)], env=dict(self.env, TEST_SPATIAL_RESULT='6'), capture_output=True)
        self.assertEqual(result.returncode, 6)
        self.assertEqual(self.events.read_text().splitlines(), ['spatial-ensure-radar'])
        self.assertFalse(self.launched.exists())

    def test_a_new_start_replaces_the_previous_selection(self):
        self.launch('--actuate')
        first = self.child
        self.launch('--no-actuate')
        first.communicate(timeout=2)
        stored = self.selection()
        self.assertEqual((stored['controller'], stored['actuate'], stored['owner_pid']),
                         ('custom', False, self.child.pid))

    def test_official_start_is_refused_while_the_custom_controller_sends_motor_commands(self):
        script = self.root/'g1_multi_policy.py'
        script.write_text('import time\ntime.sleep(30)\n')
        controller = subprocess.Popen(['/usr/bin/python3', str(script), '--nodryrun'])
        try:
            time.sleep(.2)
            result = self.run_entry('start', '--actuate', '--controller', 'official')
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('自研运控仍在运行', result.stderr)
            self.assertIn(str(controller.pid), result.stderr)
            self.assertFalse(self.events.exists(), 'a refused start cleaned up or launched something')
            self.assertFalse(self.launched.exists())
            self.assertFalse((self.root/'runtime/controller.json').exists())
            self.assertFalse((self.root/'.cache/g1-debug-locks').exists())
        finally:
            controller.kill()
            controller.wait(timeout=2)


if __name__ == '__main__':
    unittest.main()
