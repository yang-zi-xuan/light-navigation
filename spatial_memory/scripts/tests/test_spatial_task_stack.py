"""Offline ownership and Windows reporting-contention checks. No robot access."""
import importlib.util
import argparse
import contextlib
import io
import json
import os
import shlex
import socket
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

SCRIPT = Path(__file__).resolve().parents[1] / 'spatial_task_stack.py'
spec = importlib.util.spec_from_file_location('spatial_stack_under_test', SCRIPT)
stack = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stack)


class LifecycleTests(unittest.TestCase):
    def test_legacy_owner_rechecks_identity_without_restarting(self):
        current = {'owner_running': True, 'run_id': 'existing', 'host': 'g1-15-wired'}
        with patch.object(sys, 'argv', ['spatial_task_stack.py', 'start']), \
                patch.object(stack, 'status', return_value=current), \
                patch.object(stack, 'check_board') as board, \
                patch.object(stack.subprocess, 'Popen') as spawn, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(stack.main(), 0)
            board.assert_called_once()
            spawn.assert_not_called()

    def test_stop_never_calls_remote_perception(self):
        current = {'owner_running': True, 'run_id': 'existing'}
        with patch.object(sys, 'argv', ['spatial_task_stack.py', 'stop']), \
                patch.object(stack, 'status', side_effect=[current, {'owner_running': False}]), \
                patch.object(stack, 'atomic_json'), patch.object(stack.time, 'sleep'), \
                patch.object(stack, 'ssh_probe') as remote, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(stack.main(), 0)
            remote.assert_not_called()

    def test_duplicate_start_creates_no_process(self):
        with patch.object(sys, 'argv', ['spatial_task_stack.py', 'start']), \
                patch.object(stack, 'status', return_value={'owner_running': True, 'run_id': 'existing', 'serial':'1421426022480'}), \
                patch.object(stack.subprocess, 'Popen') as spawn, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(stack.main(), 0)
            spawn.assert_not_called()

    def test_other_target_cannot_reuse_existing_owner(self):
        current = dict(owner_running=True, host='other-robot', serial='different')
        with patch.object(stack, 'status', return_value=current), patch.object(stack.subprocess, 'Popen') as spawn:
            with self.assertRaisesRegex(RuntimeError, 'different host'):
                stack.main(['start'])
            spawn.assert_not_called()

    def test_login_is_idempotent_and_preserves_existing_owner(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(stack, 'status', return_value=dict(owner_running=True, serial='1421426022480')), \
                patch.object(stack, 'supervisor') as supervisor:
            self.assertEqual(stack.main(['login','--runtime-dir',directory]),0)
            supervisor.assert_not_called()

    def test_autostart_is_explicit_profile_and_backed_up(self):
        with tempfile.TemporaryDirectory() as directory, \
                patch.object(stack, 'read_autostart', return_value=None), \
                patch.object(stack, 'write_autostart') as write, \
                patch.object(stack, 'check_board') as board, \
                patch.object(Path, 'is_file', return_value=True), contextlib.redirect_stdout(io.StringIO()):
            stack.main(['enable-autostart','--runtime-dir',directory])
            command=write.call_args.args[0]
            self.assertIn('pythonw.exe',command)
            self.assertIn('--host g1-15-wired',command)
            self.assertIn('--serial 1421426022480',command)
            self.assertIn(' login ',command)
            self.assertNotIn('perception',command)
            backups=list((Path(directory)/'autostart-backups').glob('*.json'))
            self.assertEqual(len(backups),1)
            self.assertIsNone(json.loads(backups[0].read_text())['previous'])
            with patch.object(stack, 'read_autostart', return_value=command):
                stack.main(['enable-autostart','--runtime-dir',directory])
            self.assertEqual(write.call_count,1)
            self.assertEqual(board.call_count,2)

    def test_autostart_preserves_other_workspace_registration(self):
        with patch.object(stack,'read_autostart',return_value='other-workspace.py login'), \
                patch.object(stack,'write_autostart') as write:
            with self.assertRaisesRegex(RuntimeError,'another workspace'):
                stack.main(['disable-autostart'])
            write.assert_not_called()

    def test_wrong_board_is_rejected_before_forwarding(self):
        with patch.object(stack, 'ssh_probe', return_value=b'wrong-board\0'):
            with self.assertRaises(ValueError):
                stack.check_board(argparse.Namespace(serial='expected'), lambda: False)

    def test_locked_owner_can_be_observed_without_reading_locked_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            lock = stack.OwnerLock(root)
            try:
                with self.assertRaises(RuntimeError):
                    stack.OwnerLock(root)
            finally:
                lock.close()
            stack.OwnerLock(root).close()

    def test_atomic_replace_recovers_from_short_windows_contention(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'run.json'
            target.write_text('{"previous":true}')
            original = Path.replace
            attempts = []

            def transient(path, destination):
                attempts.append(path)
                if len(attempts) <= 3:
                    raise PermissionError('simulated sharing violation')
                return original(path, destination)

            with patch.object(Path, 'replace', transient):
                stack.atomic_json(target, {'current': True})
            self.assertEqual(json.loads(target.read_text()), {'current': True})
            self.assertEqual(len(attempts), 4)
            self.assertEqual(list(target.parent.glob('*.tmp')), [])

    def test_replace_failure_preserves_previous_complete_state(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'run.json'
            target.write_text('{"previous":true}')
            with patch.object(Path, 'replace', side_effect=PermissionError('busy')):
                with self.assertRaises(PermissionError):
                    stack.atomic_json(target, {'current': True})
            self.assertEqual(json.loads(target.read_text()), {'previous': True})
            self.assertEqual(list(target.parent.glob('*.tmp')), [])

    def test_reporting_failure_keeps_children_alive_until_owned_stop(self):
        self.run_isolated_supervisor('heartbeat')

    def test_reconnect_keeps_one_service_and_rechecks_identity(self):
        self.run_isolated_supervisor('reconnect')

    def test_offline_login_creates_no_cache_workers_or_tunnel(self):
        self.run_isolated_supervisor('offline')

    def test_occupied_forward_port_is_preserved(self):
        with socket.socket() as owner:
            owner.bind(('127.0.0.1', 0))
            owner.listen()
            args = argparse.Namespace(bridge_port=owner.getsockname()[1])
            with patch.object(stack, 'ssh_probe') as probe:
                with self.assertRaises(OSError):
                    stack.check_forward_ports(args, lambda: False)
                probe.assert_not_called()
            with socket.create_connection(owner.getsockname(), timeout=1):
                pass

    def test_remote_port_fallback_is_bounded_and_reuse_uses_requested_port(self):
        with socket.socket() as listener:
            listener.bind(('127.0.0.1',0))
            port=listener.getsockname()[1]
        args=argparse.Namespace(bridge_port=port,remote_bridge_port=18765,remote_task_port=9228,
                                host='g1-15-wired',port=9228,serial='1421426022480',state_dir=Path.cwd())
        with patch.object(stack,'ssh_probe',return_value=b'{"port":9229}') as probe:
            stack.check_forward_ports(args,lambda:False)
        self.assertEqual(args.remote_task_port,9229)
        self.assertIn('[9228, 9229, 9230]',probe.call_args.args[1])
        self.assertNotIn('9231',probe.call_args.args[1])
        args.remote_task_port=9228
        stack.check_existing(args,dict(host=args.host,serial=args.serial,
                                      remote_task_port=9229,requested_remote_task_port=9228))

    @unittest.skipUnless(sys.platform.startswith('linux'), 'execute remote Linux registration locally')
    def test_reconnect_keeps_the_onboard_endpoint_and_updates_its_fallback(self):
        import fcntl
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory) / '.cache/g1-spatial-tasks'
            root.mkdir(parents=True)
            current = root / 'endpoint.json'
            fallback = root / 'workstation-endpoint.json'
            current.write_text('{"nonce":"onboard"}')
            def run_remote(args, command, stopped):
                argv = shlex.split(command)
                subprocess.run([sys.executable, *argv[1:]], env=dict(os.environ, HOME=directory), check=True)
            args = argparse.Namespace(remote_task_port=9230, instance_nonce='a'*32, serial='1421426022480')
            with patch.object(stack, 'ssh_probe', side_effect=run_remote):
                with (root / 'onboard.lock').open('a') as owner:
                    fcntl.flock(owner, fcntl.LOCK_EX)
                    stack.publish_endpoint(args, lambda: False)
                    self.assertEqual(json.loads(current.read_text()), {'nonce':'onboard'})
                    self.assertEqual(json.loads(fallback.read_text())['nonce'], args.instance_nonce)
                args.instance_nonce = 'b'*32
                stack.publish_endpoint(args, lambda: False)
                self.assertEqual(json.loads(current.read_text())['nonce'], args.instance_nonce)
                self.assertEqual(current.read_bytes(), fallback.read_bytes())
                self.assertEqual(current.stat().st_mode & 0o777, 0o600)

    def run_isolated_supervisor(self, mode):
        # This isolated supervisor launches two sleeping local Python children.
        # It uses no SSH, HTTP, ROS, live runtime directory or robot service.
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            harness = root / 'harness.py'
            harness.write_text('''
import argparse, importlib.util, json, pathlib, subprocess, sys
spec=importlib.util.spec_from_file_location('tested_stack', sys.argv[1])
s=importlib.util.module_from_spec(spec);spec.loader.exec_module(s)
root=pathlib.Path(sys.argv[2]);mode=sys.argv[3];children=[];Popen=subprocess.Popen
checks=0;service_launches=0
def tracked(*args, **kwargs):
    global service_launches
    if '# service' in args[0][-1]:service_launches+=1
    p=Popen(*args, **kwargs);children.append(p);return p
s.subprocess.Popen=tracked
def check_board(*args):
    global checks
    checks+=1
    if mode=='offline':raise ConnectionError('offline fake SSH')
    if mode=='reconnect' and checks<=2:raise ConnectionError('offline fake SSH')
s.check_board=check_board
s.check_forward_ports=lambda *args:None
s.verify_reverse_forward=lambda *args:None
s.publish_endpoint=lambda *args:None
s.health=lambda port: {'status':'unreachable'}
def commands(args):
    lifetime=.35 if mode=='reconnect' and checks==3 else 15
    return ([sys.executable,'-c','import time;time.sleep('+str(lifetime)+')'],
            [sys.executable,'-c','import time;time.sleep(15); # service'])
s.commands=commands
atomic=s.atomic_json
def reporting(path,value):
    if mode=='heartbeat' and value.get('state')=='running':
        raise PermissionError('simulated heartbeat write contention')
    return atomic(path,value)
s.atomic_json=reporting
args=argparse.Namespace(runtime_dir=root/'run',state_dir=root/'marks',host='offline',serial='fake',
                        port=19001,bridge_port=19002,remote_task_port=19001,remote_bridge_port=19002,
                        reconnect_initial_delay=.1,reconnect_max_delay=.2)
code=s.supervisor(args)
(root/'result.json').write_text(json.dumps({'exit':code,'children_stopped':all(p.poll() is not None for p in children),'checks':checks,'service_launches':service_launches}))
''', encoding='utf-8')
            with (root / 'log.txt').open('wb') as log:
                process = subprocess.Popen([sys.executable, str(harness), str(SCRIPT), str(root), mode],
                                           stdout=log, stderr=log)
                try:
                    for _ in range(80):
                        manifest = stack.read_json(root / 'run/run.json')
                        if manifest.get('run_id'):
                            break
                        time.sleep(.05)
                    self.assertTrue(manifest.get('run_id'))
                    time.sleep(2.0)
                    self.assertIsNone(process.poll(), 'Heartbeat failure terminated supervisor')
                    stack.atomic_json(root / 'run/stop.json', {'run_id': manifest['run_id']})
                    self.assertEqual(process.wait(timeout=10), 0)
                finally:
                    if process.poll() is None:
                        process.terminate()
                        process.wait(timeout=5)
            result = json.loads((root / 'result.json').read_text())
            self.assertEqual(result['exit'], 0)
            self.assertTrue(result['children_stopped'])
            self.assertEqual(result['service_launches'], 0 if mode=='offline' else 1)
            if mode == 'reconnect':
                self.assertGreaterEqual(result['checks'], 4)
            self.assertEqual((root / 'marks').is_dir(),mode!='offline')


if __name__ == '__main__':
    unittest.main()
