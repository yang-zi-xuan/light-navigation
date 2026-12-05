"""Exercise replacement of disposable body publishers with no ROS or devices."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import unittest


SOURCE = Path(__file__).resolve().parent


@unittest.skipUnless(sys.platform == 'linux' and shutil.which('flock'), 'requires Linux and flock')
class BodyLauncherTests(unittest.TestCase):
    def test_replacement_is_checkout_and_domain_scoped(self):
        with tempfile.TemporaryDirectory(prefix='Astra body launcher ') as directory:
            root = Path(directory)
            body = root / 'spatial_memory'
            body.mkdir()
            for filename in ('run_body.sh', 'body_launcher.py'):
                shutil.copyfile(SOURCE / filename, body / filename)
            (body / 'env.sh').write_text('export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"\n')
            operations = root / 'operations'
            (operations / 'cpu_scheduler').mkdir(parents=True)
            (operations / 'cpu_scheduler/enroll.sh').write_text('astra_cpu_enroll() { :; }\n')
            (operations / 'g1_sensor_recorder').mkdir()
            guard = Path('g1_sensor_recorder/rgbd_process_guard.py')
            shutil.copyfile(SOURCE.parent / 'operations' / guard, operations / guard)
            entry = Path('install/g1_spatial_memory/lib/g1_spatial_memory/g1_body_model')
            (body / entry).parent.mkdir(parents=True)
            (body / entry).write_text('''import os, signal, time
from pathlib import Path
events = Path(os.environ['BODY_TEST_EVENTS'])
def record(state):
    with events.open('a') as stream:
        stream.write(f'{state} {os.getpid()} {os.environ["ROS_DOMAIN_ID"]}\\n')
def stop(*_):
    time.sleep(0.12)
    record('released')
    raise SystemExit(0)
signal.signal(signal.SIGINT, stop)
record('started')
while True:
    time.sleep(0.05)
''')
            other_checkout = root / 'elsewhere/spatial_memory'
            (other_checkout / entry).parent.mkdir(parents=True)
            (other_checkout / entry).symlink_to(body / entry)
            events = root / 'events'
            children = []

            def start(args, domain):
                env = dict(os.environ, BODY_TEST_EVENTS=str(events), ROS_DOMAIN_ID=str(domain))
                child = subprocess.Popen(args, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                children.append(child)
                for _ in range(150):
                    if events.exists() and ('started %d %d' % (child.pid, domain)) in events.read_text():
                        return child
                    if child.poll() is not None:
                        self.fail(str(child.communicate()))
                    time.sleep(0.025)
                self.fail('body publisher did not start')

            wrapper = ['bash', str(body / 'run_body.sh')]
            try:
                old = start(['/usr/bin/python3', str(body / entry)], 31)
                other_domain = start(wrapper, 32)
                other_workspace = start(['/usr/bin/python3', str(other_checkout / entry)], 31)
                first = start(wrapper, 31)
                second = start(wrapper, 31)
                self.assertEqual(old.wait(timeout=1), 0)
                self.assertEqual(first.wait(timeout=1), 0)
                lines = events.read_text().splitlines()
                for previous, replacement in ((old, first), (first, second)):
                    self.assertLess(lines.index(f'released {previous.pid} 31'), lines.index(f'started {replacement.pid} 31'))
                for child in (other_domain, other_workspace, second):
                    self.assertIsNone(child.poll())
            finally:
                for child in children:
                    if child.poll() is None:
                        child.terminate()
                    child.communicate(timeout=3)


if __name__ == '__main__':
    unittest.main()
