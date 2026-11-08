"""Check collection enrollment ordering and owner PIDs without starting sensors."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


WORKSPACE = Path(__file__).resolve().parents[1]


class SensorCpuEntryTests(unittest.TestCase):
    def run_entry(self, name, scheduler_status=0, args=()):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            entry = root / name
            shutil.copyfile(WORKSPACE / name, entry)
            scheduler = root / 'cpu_scheduler'
            scheduler.mkdir()
            (scheduler / 'enroll.sh').write_text(
                'astra_cpu_enroll() {\n'
                '  echo "cpu:$1" >> "$TEST_EVENTS"\n'
                '  return "$TEST_SCHEDULER_RESULT"\n'
                '}\n')
            setup = root / 'hiking_deploy_g1/setup_g1_foxy.sh'
            setup.parent.mkdir()
            setup.write_text(
                'echo setup >> "$TEST_EVENTS"\n'
                'python() { echo "acquire:$6" >> "$TEST_EVENTS"; }\n')
            hub = root / 'zixuan.yang-dev/sensor_hub/scripts/start_sensor_hub.sh'
            hub.parent.mkdir(parents=True)
            hub.write_text(
                'echo "hub:$$" >> "$TEST_EVENTS"\n'
                'printf \'%s\\0\' "$@"\n')
            events = root / 'events'
            process = subprocess.Popen(
                ['bash', str(entry), *args], text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                env=dict(os.environ, TEST_EVENTS=str(events), TEST_SCHEDULER_RESULT=str(scheduler_status)))
            stdout, stderr = process.communicate(timeout=5)
            return process.returncode, process.pid, events.read_text().splitlines(), stdout, stderr

    def test_collection_enrolls_before_setup_and_preserves_camera_owner_pid(self):
        for name in ('run_phone_sensors.sh', 'run_g1_15_sensors.sh'):
            with self.subTest(entry=name):
                code, pid, events, _, stderr = self.run_entry(name)
                self.assertEqual(code, 0, stderr)
                expected = ['cpu:phone', 'setup']
                if name == 'run_g1_15_sensors.sh':
                    expected.append('acquire:{}'.format(pid))
                expected.append('hub:{}'.format(pid))
                self.assertEqual(events, expected)

    def test_phone_profiles_forward_launch_arguments_without_camera_acquisition(self):
        launch_args = ('use_sim_time:=false', 'label:=phone and Pocket 3',
                       'literal:=$(must_not_run)')
        for profile_args, config_name in (((), 'sensors_phone.yaml'),
                                          (('--pocket3',), 'sensors_codex.yaml')):
            with self.subTest(args=profile_args):
                code, pid, events, stdout, stderr = self.run_entry(
                    'run_phone_sensors.sh', args=profile_args + launch_args)
                self.assertEqual(code, 0, stderr)
                self.assertEqual(events, ['cpu:phone', 'setup', 'hub:{}'.format(pid)])
                forwarded = stdout.split('\0')
                self.assertEqual(forwarded[-1], '')
                self.assertEqual(forwarded[1:-1], list(launch_args))
                self.assertTrue(forwarded[0].startswith('config:=/'), forwarded[0])
                self.assertTrue(forwarded[0].endswith(
                    '/zixuan.yang-dev/sensor_hub/config/' + config_name), forwarded[0])

    def test_failed_scheduler_prevents_collection_replacement_and_camera_acquisition(self):
        for name, args in (('run_phone_sensors.sh', ()),
                           ('run_phone_sensors.sh', ('--pocket3',)),
                           ('run_g1_15_sensors.sh', ())):
            with self.subTest(entry=name, args=args):
                code, _, events, _, _ = self.run_entry(name, scheduler_status=71, args=args)
                self.assertEqual(code, 71)
                self.assertEqual(events, ['cpu:phone'])

    def test_stack_scheduler_failure_preserves_the_phone_service(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            serial = root / 'serial'
            serial.write_text('1421426022480\n')
            entry = root / 'robot_stack.sh'
            entry.write_text((WORKSPACE / 'robot_stack.sh').read_text().replace(
                '/sys/firmware/devicetree/base/serial-number', str(serial)))
            scheduler = root / 'cpu_scheduler'
            scheduler.mkdir()
            (scheduler / 'enroll.sh').write_text('astra_cpu_enroll() { return 71; }\n')
            binaries = root / 'bin'
            binaries.mkdir()
            events = root / 'events'
            for name in ('systemctl', 'systemd-run'):
                executable = binaries / name
                executable.write_text('#!/bin/bash\necho touched >> "$TEST_EVENTS"\nexit 99\n')
                executable.chmod(0o755)
            result = subprocess.run(
                ['bash', str(entry), 'start'], text=True, capture_output=True, timeout=5,
                env=dict(os.environ, PATH=str(binaries) + os.pathsep + os.environ['PATH'],
                         TEST_EVENTS=str(events)))
            self.assertEqual(result.returncode, 71, result.stderr)
            self.assertFalse(events.exists())


if __name__ == '__main__':
    unittest.main()
