"""Exercise the real shell entry with fake guard/ROS commands, never hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import unittest


@unittest.skipUnless(Path('/opt/ros/foxy/setup.bash').exists() and shutil.which('bash'),
                     'requires the target Linux ROS setup scripts')
class FusionStartupTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='radar_startup_test_')
        self.root = Path(self.temporary.name)
        scripts = self.root/'scripts'
        scripts.mkdir()
        (self.root/'install').mkdir()
        binaries = self.root/'bin'
        binaries.mkdir()
        original = Path(__file__).with_name('fusion_control.sh').read_text()
        # Isolate the lock too: never acquire the production radar's lock.
        original = original.replace('/tmp/longan-lidar-fusion-${UID}.lock', str(self.root/'test.lock'))
        self.entry = scripts/'fusion_control.sh'
        self.entry.write_text(original)
        (self.root/'dds.bash').write_text('true\n')
        (self.root/'install/setup.bash').write_text('export PATH="$TEST_BIN:$PATH"\n')
        (scripts/'build_g1_workspace.sh').write_text('echo build >> "$TEST_EVENTS"\n')
        (binaries/'python3').write_text('''#!/usr/bin/env bash
if [[ "$1" == - ]]; then cat >/dev/null; exit 0; fi
echo guard >> "$TEST_EVENTS"
exit "${TEST_GUARD_RESULT:-0}"
''')
        (binaries/'ros2').write_text('''#!/usr/bin/env bash
echo "ros2 $*" >> "$TEST_EVENTS"
if [[ "$1" == launch ]]; then
  touch "$TEST_LAUNCHED"
  while [[ ! -f "$TEST_RELEASE" ]]; do sleep .05; done
fi
''')
        for path in binaries.iterdir():
            path.chmod(0o755)
        self.events = self.root/'events'
        self.release = self.root/'release'
        self.launched = self.root/'launched'
        self.env = dict(os.environ, TEST_BIN=str(binaries), TEST_EVENTS=str(self.events),
                        TEST_LAUNCHED=str(self.launched), TEST_RELEASE=str(self.release),
                        G1_DDS_SETUP=str(self.root/'dds.bash'), G1_ROS_DOMAIN_ID='185')
        self.child = None

    def tearDown(self):
        self.release.touch()
        if self.child:
            try:
                self.child.communicate(timeout=5)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.communicate()
        self.temporary.cleanup()

    def run_entry(self, *args, **environment):
        return subprocess.run(['bash', str(self.entry), *args], env=dict(self.env, **environment),
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=5)

    def test_duplicate_start_does_not_run_cleanup_again(self):
        self.child = subprocess.Popen(['bash', str(self.entry), 'start', '--actuate'], env=self.env,
                                      stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        deadline = time.monotonic()+5
        while not self.launched.exists() and time.monotonic()<deadline:
            if self.child.poll() is not None:
                self.fail('first startup exited: '+str(self.child.communicate()))
            time.sleep(.02)
        self.assertTrue(self.launched.exists())
        result = self.run_entry('start')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.events.read_text().splitlines(), [
            'guard', 'ros2 launch g1_navigation_bringup fusion.launch.py actuate:=true'])
        self.assertIsNone(self.child.poll())
        self.release.touch()
        self.assertEqual(self.child.wait(timeout=5), 0)

    def test_failed_cleanup_prevents_ros_launch(self):
        result = self.run_entry('start', TEST_GUARD_RESULT='1')
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(self.events.read_text().splitlines(), ['guard'])
        self.assertFalse(self.launched.exists())

    def test_non_start_actions_do_not_cleanup(self):
        for action in ('build', 'pause', 'resume', 'status'):
            result = self.run_entry(action)
            self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn('guard', self.events.read_text().splitlines())

    def test_invalid_start_arguments_do_not_cleanup(self):
        for args in (('start', '--bad'), ('start', '--actuate', 'unexpected')):
            result = self.run_entry(*args)
            self.assertNotEqual(result.returncode, 0)
        self.assertFalse(self.events.exists())


if __name__ == '__main__':
    unittest.main()
