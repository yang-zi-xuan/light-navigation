"""Fake inventories plus a temporary launcher; no camera or host PID signals."""
from dataclasses import replace
import importlib.util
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


SOURCE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('rgbd_guard_under_test', SOURCE / 'rgbd_process_guard.py')
guard = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = guard
spec.loader.exec_module(guard)


def frontend(pid=100):
    return guard.Process(pid, pid * 100, os.getuid(), ('python3', str(guard.ENTRY)))


class GuardTests(unittest.TestCase):
    def test_service_detection_distinguishes_supervisors_from_session_containers(self):
        for cgroup in ('0::/system.slice/custom-capture.service',
                       '1:name=systemd:/user.slice/user-1000.slice/user@1000.service/app.slice/custom-capture.service'):
            self.assertEqual(guard.service_from_cgroup(cgroup), 'custom-capture.service')
        for cgroup in ('0::/system.slice/ssh.service', '0::/system.slice/sshd.service',
                       '0::/user.slice/user-1000.slice/session-1.scope',
                       '0::/user.slice/user-1000.slice/user@1000.service/app.slice/terminal.scope',
                       '0::/astra-workload.slice/phone.slice'):
            self.assertEqual(guard.service_from_cgroup(cgroup), '')

    def test_only_exact_workspace_frontend_is_matched(self):
        for argv in (('python3', str(guard.ENTRY)), ('python3.8', '-u', str(guard.ENTRY), '--preview'),
                     ('python3', str(guard.LEGACY_ENTRY))):
            self.assertTrue(guard.is_frontend(replace(frontend(), argv=argv)))
        for argv in (('python3', '/other/g1_sensor_recorder/rgbd_capture.py'), ('python3', '-c', str(guard.ENTRY)),
                     ('grep', str(guard.ENTRY)), ('python3', 'rgbd_capture.py'),
                     ('python3', str(SOURCE / 'camera_control.py')), ('ros2', 'launch', 'fusion')):
            self.assertFalse(guard.is_frontend(replace(frontend(), argv=argv)))
        self.assertFalse(guard.is_frontend(replace(frontend(), state='Z')))

    def test_foreign_users_and_supervised_frontends_block_before_any_signal(self):
        for bad in (replace(frontend(101), uid=os.getuid() + 1),
                    replace(frontend(101), service='custom-capture.service')):
            with self.subTest(bad=bad), patch.object(guard.os, 'kill') as kill:
                with self.assertRaises(RuntimeError):
                    guard.stop_previous(scan=lambda: [frontend(), bad])
                kill.assert_not_called()

    def test_signaling_revalidates_identity_and_leaves_reused_pids_alone(self):
        old = frontend()
        for current in (None, replace(old, start_time=42), replace(old, uid=old.uid + 1),
                        replace(old, state='Z')):
            with self.subTest(current=current), patch.object(guard, 'read_process', return_value=current), \
                    patch.object(guard.os, 'kill') as kill:
                guard.send_signal(old, signal.SIGINT)
                kill.assert_not_called()

    def stop_world(self, initial, after_signal):
        items = {p.pid: p for p in initial}
        now, signals = [0.], []
        def send(process, number):
            signals.append((process.pid, number))
            after_signal(items, process, number)
        def sleep(seconds):
            now[0] += seconds
        guard.stop_previous(scan=lambda: initial, read=items.get, send=send,
                            clock=lambda: now[0], sleep=sleep, grace=(.2, .2),
                            announce=lambda *_: None)
        return signals

    def test_interrupt_waits_for_old_frontend_and_preserves_other_processes(self):
        old = frontend()
        controller = replace(frontend(101), argv=('python3', '/controller.py'))
        signals = self.stop_world([old, controller], lambda items, proc, _: items.pop(proc.pid))
        self.assertEqual(signals, [(old.pid, signal.SIGINT)])

    def test_stopped_frontend_is_resumed_for_cleanup(self):
        old = replace(frontend(), state='T')
        signals = self.stop_world([old], lambda items, proc, number:
                                  items.pop(proc.pid) if number == signal.SIGCONT else None)
        self.assertEqual(signals, [(old.pid, signal.SIGINT), (old.pid, signal.SIGCONT)])

    def test_stuck_frontend_gets_term_then_blocks_start(self):
        with self.assertRaisesRegex(RuntimeError, '本次未启动'):
            self.stop_world([frontend()], lambda *_: None)


class LauncherTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which('flock'), 'requires flock')
    def test_repeated_launcher_waits_for_old_release_before_new_acquire(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            shutil.copyfile(SOURCE.parents[1] / 'run_rgbd.sh', root / 'run_rgbd.sh')
            capture = root / 'operations/g1_sensor_recorder'
            capture.mkdir(parents=True)
            for name in ('rgbd_capture.py', 'rgbd_process_guard.py'):
                shutil.copyfile(SOURCE / name, capture / name)
            deploy = root / 'hiking_deploy_g1'
            config = deploy / 'instinct_onboard/configs/g1_four_policies.yaml'
            config.parent.mkdir(parents=True)
            config.write_text('camera: {color_zmq_addr: rgb, history_zmq_addr: depth}\n')
            binary = root / 'bin'
            binary.mkdir()
            (binary / 'python').symlink_to(sys.executable)
            (deploy / 'setup_g1_foxy.sh').write_text('export PATH="' + str(binary) + ':$PATH"\n')
            (capture / 'camera_control.py').write_text('''import os, time
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2] / 'hiking_deploy_g1'
def record(message):
    with open(os.environ['RGBD_TEST_EVENTS'], 'a') as stream:
        stream.write(message + ' ' + str(os.getpid()) + '\\n')
def acquire(*_):
    record('acquire')
    return {'pid': os.getpid()}
def release(*_):
    time.sleep(.15)
    record('released')
def _alive(_):
    return True
''')
            (capture / 'rgbd_preview.py').write_text('def wait_ready(*_): pass\ndef preview(*_): pass\ndef require_display(): pass\n')
            events = root / 'events'
            env = dict(os.environ, RGBD_TEST_EVENTS=str(events))
            children = []
            def start():
                process = subprocess.Popen(['bash', str(root / 'run_rgbd.sh')], env=env,
                                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                children.append(process)
                deadline = time.monotonic() + 6
                while time.monotonic() < deadline:
                    if events.exists() and ('acquire %d\n' % process.pid) in events.read_text():
                        return process
                    if process.poll() is not None:
                        self.fail(str(process.communicate()))
                    time.sleep(.02)
                self.fail('launcher did not acquire')
            try:
                first = start()
                second = start()
                self.assertEqual(first.wait(timeout=3), 0)
                self.assertIsNone(second.poll())
                lines = events.read_text().splitlines()
                self.assertLess(lines.index('released %d' % first.pid),
                                lines.index('acquire %d' % second.pid))
            finally:
                for process in children:
                    if process.poll() is None:
                        process.terminate()
                    process.communicate(timeout=5)


if __name__ == '__main__':
    unittest.main()
