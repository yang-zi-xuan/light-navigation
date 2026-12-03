"""Check collection enrollment ordering and owner PIDs without starting sensors."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


WORKSPACE = Path(__file__).resolve().parents[1]


class SensorCpuEntryTests(unittest.TestCase):
    def run_entry(self, name, scheduler_status=0, args=(), camera_status=0, config=None):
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
            setup.write_text('echo setup >> "$TEST_EVENTS"\n')
            recorder = root / 'g1_sensor_recorder'
            recorder.mkdir()
            (recorder / 'camera_control.py').write_text(
                'import os, sys\n'
                'from pathlib import Path\n'
                'args = sys.argv[1:]\n'
                'assert args[0] == "acquire", args\n'
                'pid = args[args.index("--pid") + 1]\n'
                'assert args[args.index("--owner") + 1] == "g1-15-sensors-" + pid\n'
                'mode = "if-free" if "--if-free" in args else "required"\n'
                'with Path(os.environ["TEST_EVENTS"]).open("a") as f:\n'
                '    print("acquire:" + pid + ":" + mode, file=f)\n'
                'sys.exit(int(os.environ["TEST_CAMERA_RESULT"]))\n')
            (recorder / 'd435_collection_config.py').write_text(
                'import os, sys\n'
                'from pathlib import Path\n'
                'args = sys.argv[1:]\n'
                'inspect = args[0] == "--uses-d435"\n'
                'source = Path(args[1] if inspect else args[0])\n'
                'assert source.is_file(), source\n'
                'if inspect:\n'
                '    print("no" if source.name == "phone-only.yaml" else "yes")\n'
                'else:\n'
                '    assert len(args) == 2, args\n'
                '    with Path(os.environ["TEST_EVENTS"]).open("a") as f:\n'
                '        print("derive:" + source.name, file=f)\n'
                '    print(Path(args[1]) / "camera-free.yaml")\n')
            # The device images use a virtual environment with a python command.
            binary = root / 'bin'
            binary.mkdir()
            (binary / 'python').symlink_to(sys.executable)
            default_dir = root / 'zixuan.yang-dev/sensor_hub/config'
            default_dir.mkdir(parents=True)
            (default_dir / 'sensors_g1_15.yaml').touch()
            for profile in ('env-config.yaml', 'first.yaml', 'last with space.yaml', 'phone-only.yaml'):
                (root / profile).touch()
            hub = root / 'zixuan.yang-dev/sensor_hub/scripts/start_sensor_hub.sh'
            hub.parent.mkdir(parents=True)
            hub.write_text(
                'echo "hub:$$" >> "$TEST_EVENTS"\n'
                'printf \'%s\\0\' "$@"\n')
            events = root / 'events'
            environment = dict(os.environ, TEST_EVENTS=str(events), TEST_SCHEDULER_RESULT=str(scheduler_status),
                               TEST_CAMERA_RESULT=str(camera_status), PATH=str(binary) + os.pathsep + os.environ['PATH'])
            environment.pop('G1_SENSOR_CONFIG', None)
            if config is not None:
                environment['G1_SENSOR_CONFIG'] = str(root / config)
            process = subprocess.Popen(
                ['bash', str(entry), *args], text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                cwd=root, env=environment)
            stdout, stderr = process.communicate(timeout=5)
            return process.returncode, process.pid, events.read_text().splitlines(), stdout, stderr

    def test_collection_enrolls_before_setup_and_preserves_camera_owner_pid(self):
        for name in ('run_phone_sensors.sh', 'run_g1_15_sensors.sh'):
            with self.subTest(entry=name):
                code, pid, events, _, stderr = self.run_entry(name)
                self.assertEqual(code, 0, stderr)
                expected = ['cpu:phone', 'setup']
                if name == 'run_g1_15_sensors.sh':
                    expected.append('acquire:{}:if-free'.format(pid))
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

    def test_busy_camera_skips_depth_and_uses_the_last_config_override(self):
        forwarded = ('use_sim_time:=false', 'label:=literal $(must_not_run)')
        args = ('config:=first.yaml', forwarded[0], 'config:=last with space.yaml', forwarded[1])
        code, pid, events, stdout, stderr = self.run_entry(
            'run_g1_15_sensors.sh', camera_status=75, config='env-config.yaml', args=args)
        self.assertEqual(code, 0, stderr)
        self.assertEqual(events, ['cpu:phone', 'setup', 'acquire:{}:if-free'.format(pid),
                                  'derive:last with space.yaml', 'hub:{}'.format(pid)])
        launch_args = stdout.rstrip('\0').split('\0')
        profiles = [arg for arg in launch_args if arg.startswith('config:=')]
        self.assertEqual(len(profiles), 1)
        self.assertTrue(profiles[0].endswith('/camera-free.yaml'), profiles)
        self.assertEqual([arg for arg in launch_args if not arg.startswith('config:=')], list(forwarded))

    def test_no_depth_skips_camera_and_non_camera_profile_keeps_its_configuration(self):
        cases = [(('--no-depth',), 'env-config.yaml', 'camera-free.yaml'),
                 ((), 'phone-only.yaml', 'phone-only.yaml')]
        for args, config, selected in cases:
            with self.subTest(args=args, profile=config):
                code, pid, events, stdout, stderr = self.run_entry(
                    'run_g1_15_sensors.sh', args=args, config=config, camera_status=11)
                self.assertEqual(code, 0, stderr)
                expected = ['cpu:phone', 'setup']
                if args:
                    expected.append('derive:' + config)
                self.assertEqual(events, expected + ['hub:{}'.format(pid)])
                self.assertEqual(len(stdout.rstrip('\0').split('\0')), 1)
                self.assertTrue(stdout.rstrip('\0').endswith('/' + selected), stdout)

    def test_relative_config_from_the_caller_survives_the_hub_change_of_directory(self):
        code, _, _, stdout, stderr = self.run_entry(
            'run_g1_15_sensors.sh', config='env-config.yaml', args=('config:=last with space.yaml',))
        self.assertEqual(code, 0, stderr)
        forwarded, = stdout.rstrip('\0').split('\0')
        self.assertTrue(forwarded.startswith('config:='), forwarded)
        path = Path(forwarded[len('config:='):])
        self.assertEqual(path.name, 'last with space.yaml')
        self.assertTrue(path.is_absolute(), path)

    def test_only_auto_busy_can_downgrade_camera_errors(self):
        for args, error, mode in [((), 42, 'if-free'), (('--require-depth',), 75, 'required'),
                                  (('--require-depth',), 42, 'required')]:
            with self.subTest(args=args, error=error):
                code, pid, events, _, stderr = self.run_entry('run_g1_15_sensors.sh', args=args, camera_status=error)
                self.assertEqual(code, error, stderr)
                self.assertEqual(events, ['cpu:phone', 'setup', 'acquire:{}:{}'.format(pid, mode)])

    def test_required_depth_uses_strict_acquire_and_rejects_a_camera_free_profile(self):
        code, pid, events, stdout, stderr = self.run_entry(
            'run_g1_15_sensors.sh', args=('--require-depth',), config='env-config.yaml')
        self.assertEqual(code, 0, stderr)
        self.assertEqual(events, ['cpu:phone', 'setup', 'acquire:{}:required'.format(pid), 'hub:{}'.format(pid)])
        self.assertTrue(stdout.rstrip('\0').endswith('/env-config.yaml'), stdout)
        code, _, events, _, stderr = self.run_entry(
            'run_g1_15_sensors.sh', args=('--require-depth',), config='phone-only.yaml')
        self.assertEqual(code, 2, stderr)
        self.assertEqual(events, ['cpu:phone', 'setup'])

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
