"""Instance ownership checks without launching ROS or signalling production processes."""
from dataclasses import replace
import contextlib
import importlib.util
import io
import json
import os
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

    def test_split_radar_preserves_orphaned_combined_motion(self):
        state = {'pid': 10, 'start_time': 54, 'token': 'radar', 'companion_token': 'motion'}
        with patch.dict(os.environ, {'G1_SONIC_SPLIT_RADAR': '1'}), \
                patch.object(lifecycle, 'read_owned_state', return_value=state), \
                patch.object(lifecycle, 'read_process', return_value=None), \
                patch.object(lifecycle, 'owned_processes', side_effect=[{}, {55: object()}]), \
                patch.object(lifecycle, 'stop_owned_children') as cleanup:
            with self.assertRaisesRegex(RuntimeError, '旧雷达或运动桥'):
                lifecycle.run_owned('/work', ['fake-launch'])
        cleanup.assert_not_called()

    def test_shutdown_reused_owner_pid_is_never_signalled(self):
        state = dict(root='/work', uid=UID, pid=10, start_time=1000, token='a'*32)
        replacement = process(10, ['/robot/camera'], start=9999)
        with patch.object(lifecycle, 'read_owned_state', side_effect=[state, None]), \
                patch.object(lifecycle, 'read_process', return_value=replacement), \
                patch.object(lifecycle, 'stop_owned_children') as cleanup, \
                patch.object(lifecycle, 'send_signal') as send:
            lifecycle.shutdown_owned('/work')
        cleanup.assert_called_once_with(state, token=state["token"])
        send.assert_not_called()


class OwnedLifecycleRetryTests(unittest.TestCase):
    """Run the actual supervision loop with disposable identities and virtual time."""

    def run_generations(self, durations, cleanup_seconds=0, stop_in_backoff=False):
        clock = [0.0]
        starts, exits, states, handlers, cleanups = [], [], [], {}, []

        class Child:
            def __init__(self, duration, returncode, generation):
                self.pid = 200 + generation
                self.returncode = None
                self.deadline = clock[0] + duration
                self.exit_code = returncode

            def poll(self):
                if clock[0] + 1e-9 >= self.deadline:
                    if self.returncode is None:
                        exits.append(clock[0])
                    self.returncode = self.exit_code
                return self.returncode

            def wait(self, timeout):
                self.returncode = self.exit_code
                return self.returncode

        def launch(*args, **kwargs):
            # A reserved ownership refusal ends the harness without another retry.
            index = len(starts)
            starts.append(clock[0])
            duration = durations[index] if index < len(durations) else 0
            return Child(duration, 7 if index < len(durations) else 73, index)

        def sleep(seconds):
            clock[0] += seconds
            if stop_in_backoff and states and states[-1]['phase'] == 'backoff':
                handlers[signal.SIGTERM]()

        def cleanup(state):
            cleanups.append(clock[0])
            clock[0] += cleanup_seconds

        owner = process(100, ['/fake/owner'])
        with patch.object(lifecycle.time, 'monotonic', side_effect=lambda: clock[0]), \
                patch.object(lifecycle.time, 'sleep', side_effect=sleep), \
                patch.object(lifecycle.signal, 'SIGHUP', getattr(signal, 'SIGHUP', 1), create=True), \
                patch.object(lifecycle.signal, 'signal', side_effect=lambda number, fn: handlers.update({number: fn})), \
                patch.object(lifecycle.os, 'getuid', return_value=UID, create=True), \
                patch.object(lifecycle, 'read_process', return_value=owner), \
                patch.object(lifecycle, 'read_owned_state', return_value=None), \
                patch.object(lifecycle, 'write_owned_state', side_effect=lambda root, state: states.append(dict(state))), \
                patch.object(lifecycle, 'stop_owned_children', side_effect=cleanup), \
                patch.object(lifecycle.subprocess, 'Popen', side_effect=launch), \
                contextlib.redirect_stdout(io.StringIO()):
            result = lifecycle.run_owned('/test-workspace', ['fake-launch'])
        return result, starts, exits, states, cleanups

    def test_startup_failure_backoff_follows_exponential_sequence_and_caps(self):
        result, starts, exits, states, _ = self.run_generations([.1] * 7)
        backoffs = [state for state in states if state['phase'] == 'backoff']
        expected = [.2, .4, .8, 1.6, 2.0, 2.0, 2.0]
        self.assertEqual(result, 73)
        self.assertEqual([state['retry_seconds'] for state in backoffs], expected)
        for index, delay in enumerate(expected):
            self.assertGreaterEqual(starts[index + 1] - exits[index], delay - 1e-9)
            self.assertLess(starts[index + 1] - exits[index], delay + .051)

    def test_started_generation_retries_in_point_two_seconds_and_resets_failures(self):
        result, starts, exits, states, _ = self.run_generations([.1, .1, 30.0, .1])
        backoffs = [state for state in states if state['phase'] == 'backoff']
        self.assertEqual(result, 73)
        self.assertEqual([state['retry_seconds'] for state in backoffs], [.2, .4, .2, .2])
        self.assertEqual([state['attempt'] for state in backoffs], [1, 2, 0, 1])
        self.assertGreaterEqual(starts[3] - exits[2], .2 - 1e-9)
        self.assertLess(starts[3] - exits[2], .251)

    def test_generation_started_after_five_seconds_restarts_quickly_without_backoff(self):
        # Faults after initialization (state window, speed) are frequent and must not accumulate delay.
        _, starts, exits, states, _ = self.run_generations([5.5, 6.0, 12.0, 5.5])
        backoffs = [state for state in states if state['phase'] == 'backoff']
        self.assertEqual([state['retry_seconds'] for state in backoffs], [.2] * 4)
        self.assertEqual([state['attempt'] for state in backoffs], [0] * 4)
        for index in range(3):
            self.assertLess(starts[index + 1] - exits[index], .251)

    def test_generation_dying_before_five_seconds_is_a_startup_failure(self):
        _, _, _, states, _ = self.run_generations([4.9, 4.9, 4.9])
        backoffs = [state for state in states if state['phase'] == 'backoff']
        self.assertEqual([state['retry_seconds'] for state in backoffs], [.2, .4, .8])
        self.assertEqual([state['attempt'] for state in backoffs], [1, 2, 3])

    def test_shutdown_cleanup_does_not_count_towards_started_runtime(self):
        _, starts, exits, states, cleanups = self.run_generations([4.5], cleanup_seconds=1.0)
        backoffs = [state for state in states if state['phase'] == 'backoff']
        self.assertEqual([state['retry_seconds'] for state in backoffs], [.2])
        self.assertEqual(backoffs[0]['attempt'], 1)
        self.assertGreaterEqual(starts[1] - exits[0], 1.2 - 1e-9)
        self.assertGreaterEqual(starts[1], cleanups[0] + 1.0 + .2 - 1e-9)

    def test_explicit_stop_during_short_backoff_cancels_retry(self):
        result, starts, _, states, _ = self.run_generations([30.0], stop_in_backoff=True)
        self.assertEqual(result, 0)
        self.assertEqual(len(starts), 1)
        self.assertEqual([state['retry_seconds'] for state in states if state['phase'] == 'backoff'], [.2])
        self.assertEqual(states[-1]['phase'], 'stopping')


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
