"""Instance ownership checks without launching ROS or signalling production processes."""
from dataclasses import replace
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('g1_process_lifecycle', Path(__file__).with_name('g1_process_lifecycle.py'))
lifecycle = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = lifecycle
spec.loader.exec_module(lifecycle)
UID = 1000


def process(pid, argv, ppid=1, start=None, uid=UID, state='S'):
    return lifecycle.Process(pid, ppid, start if start is not None else pid*100, uid, tuple(argv), state)


def lidar(pid=10, **kwargs):
    return process(pid, ['/fake/point_lio_enhance_node'], **kwargs)


class OwnedLifecycleTests(unittest.TestCase):
    def test_status_reports_stopped_without_saved_owner(self):
        output = io.StringIO()
        with patch.object(lifecycle, 'read_owned_state', return_value=None), contextlib.redirect_stdout(output):
            lifecycle.status_owned('/work')
        self.assertEqual(json.loads(output.getvalue())['phase'], 'stopped')

    def test_status_reports_orphan_without_signalling(self):
        state = dict(root='/work', uid=UID, pid=10, start_time=1000, token='a'*32, phase='running')
        child = replace(lidar(11), owner_token='a'*32)
        output = io.StringIO()
        with patch.object(lifecycle, 'read_owned_state', return_value=state), \
                patch.object(lifecycle, 'read_process', return_value=None), \
                patch.object(lifecycle, 'owned_processes', return_value={11:child}), \
                patch.object(lifecycle, 'send_signal') as send, contextlib.redirect_stdout(output):
            lifecycle.status_owned('/work')
        self.assertEqual(json.loads(output.getvalue())['phase'], 'orphaned')
        self.assertEqual(json.loads(output.getvalue())['owned_pids'], [11])
        send.assert_not_called()

    def test_only_instance_token_and_owner_uid_are_selected(self):
        owned = replace(lidar(10), owner_token='a'*32)
        other = replace(lidar(11), owner_token='b'*32)
        foreign = replace(lidar(12, uid=UID+1), owner_token='a'*32)
        zombie = replace(lidar(13, state='Z'), owner_token='a'*32)
        with patch.object(lifecycle, 'scan_processes', return_value={p.pid:p for p in (owned, other, foreign, zombie)}):
            self.assertEqual(lifecycle.owned_processes({'uid':UID, 'token':'a'*32}), {10:owned})

    def test_shutdown_reused_owner_pid_is_never_signalled(self):
        state = dict(root='/work', uid=UID, pid=10, start_time=1000, token='a'*32)
        replacement = process(10, ['/robot/camera'], start=9999)
        with patch.object(lifecycle, 'read_owned_state', side_effect=[state, None]), \
                patch.object(lifecycle, 'read_process', return_value=replacement), \
                patch.object(lifecycle, 'stop_owned_children') as cleanup, \
                patch.object(lifecycle, 'send_signal') as send:
            lifecycle.shutdown_owned('/work')
        cleanup.assert_called_once_with(state)
        send.assert_not_called()


@unittest.skipUnless(sys.platform.startswith('linux'), 'Linux /proc and POSIX signals required')
class OwnedLifecycleProcessTests(unittest.TestCase):
    """Exercise only disposable Python children; no ROS, sockets or devices."""

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix='g1-lifecycle-test-')
        self.root = Path(self.directory.name)
        scripts = self.root / 'scripts'
        scripts.mkdir()
        self.script = scripts / 'g1_process_lifecycle.py'
        shutil.copyfile(Path(__file__).with_name('g1_process_lifecycle.py'), self.script)
        self.owner = None
        self.identities = {}

    def tearDown(self):
        if self.owner is not None:
            if self.owner.poll() is None:
                self.owner.terminate()
                try:
                    self.owner.wait(timeout=7)
                except subprocess.TimeoutExpired:
                    self.owner.kill()
                    self.owner.wait(timeout=2)
            # Include descendants even if a regression killed the owner before
            # its finally block. Identity checks exclude PID reuse.
            for state in self.identities.values():
                lifecycle.stop_owned_children(state, grace=(.1, .1, .5))
        self.directory.cleanup()

    def launch(self, child_code):
        self.owner = subprocess.Popen(
            [sys.executable, str(self.script), '--run-owned', str(self.root), '--',
             sys.executable, '-u', '-c', child_code],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            start_new_session=True)
        return self.wait_state(lambda state: state['phase'] == 'running')

    def wait_state(self, predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            state = lifecycle.read_owned_state(self.root)
            if state:
                self.identities[state['token']] = state
                if predicate(state):
                    return state
            if self.owner.poll() is not None:
                self.fail('owner exited before expected state: ' + str(self.owner.returncode))
            time.sleep(.02)
        self.fail('timed out waiting for lifecycle state')

    def assert_stopped(self, state):
        self.assertEqual(self.owner.wait(timeout=7), 0)
        self.assertIsNone(lifecycle.read_owned_state(self.root))
        self.assertEqual(lifecycle.owned_processes(state), {})

    def test_foreground_stop_signals_clean_children_without_restart(self):
        for stop_signal in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            with self.subTest(signal=stop_signal):
                state = self.launch('import time; time.sleep(60)')
                self.owner.send_signal(stop_signal)
                self.assert_stopped(state)

    def test_unexpected_clean_and_error_exit_restart_whole_child(self):
        for returncode in (0, 7):
            with self.subTest(returncode=returncode):
                # A file gate lets the test observe generation one before it exits.
                gate = self.root / ('release-' + str(returncode))
                code = ('import pathlib,time; p=pathlib.Path(' + repr(str(gate)) + '); '
                        '\nwhile not p.exists(): time.sleep(.02)\n'
                        'raise SystemExit(' + str(returncode) + ')')
                first = self.launch(code)
                gate.touch()
                second = self.wait_state(lambda state: state['attempt'] >= 2)
                self.assertNotEqual(first['launch_pid'], second['launch_pid'])
                self.assertEqual(second['last_exit'], returncode)
                self.owner.terminate()
                self.assert_stopped(second)

    def test_explicit_shutdown_during_backoff_cancels_retry(self):
        self.launch('import time; time.sleep(.1)')
        state = self.wait_state(lambda item: item['phase'] == 'backoff')
        result = subprocess.run(
            [sys.executable, str(self.script), '--shutdown-owned', str(self.root)],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=9)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assert_stopped(state)

    def test_ownership_conflict_is_not_retried(self):
        self.launch('import time; time.sleep(.1); raise SystemExit(73)')
        self.assertEqual(self.owner.wait(timeout=3), 73)
        self.assertIsNone(lifecycle.read_owned_state(self.root))

    def test_stop_escalates_for_unresponsive_owned_child(self):
        ready = self.root / 'ready'
        code = ('import pathlib,signal,time; '
                'signal.signal(signal.SIGINT, signal.SIG_IGN); '
                'signal.signal(signal.SIGTERM, signal.SIG_IGN); '
                'pathlib.Path(' + repr(str(ready)) + ').touch(); time.sleep(60)')
        state = self.launch(code)
        deadline = time.monotonic() + 2
        while not ready.exists() and time.monotonic() < deadline:
            time.sleep(.02)
        self.assertTrue(ready.exists())
        self.owner.terminate()
        self.assert_stopped(state)


if __name__ == '__main__':
    unittest.main()
