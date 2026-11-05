"""Instance ownership checks without launching ROS or signalling production processes."""
from dataclasses import replace
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import sys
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


if __name__ == '__main__':
    unittest.main()
