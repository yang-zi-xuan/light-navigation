"""Validate console selection and port refusal using a disposable fake package."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import unittest


@unittest.skipUnless(sys.platform.startswith('linux'), 'Bash and POSIX executable fixtures required')
class JiarunConsoleEntryTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix='g1-console-entry-')
        self.root = Path(self.directory.name)
        self.share = self.root / 'install/g1_console/share/g1_console'
        for relative in ('package.xml', 'launch/console.launch.py', 'config/observe.yaml', 'web/dist/index.html'):
            path = self.share / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('fixture')
        package = self.root / 'python/g1_console'
        package.mkdir(parents=True)
        (package / '__init__.py').touch()
        (package / 'server.py').write_text(
            'import json,os,sys\n'
            'print(json.dumps({"argv":sys.argv[1:],"domain":os.getenv("ROS_DOMAIN_ID"),'
            '"ament":os.getenv("AMENT_PREFIX_PATH"),"owner":os.getenv("G1_PROCESS_OWNER")}))\n')
        (self.share / 'package.bash').write_text(
            'export PYTHONPATH="' + str(self.root / 'python') + '"\n'
            'export AMENT_PREFIX_PATH="$COLCON_CURRENT_PREFIX:$AMENT_PREFIX_PATH"\n')
        with socket.socket() as probe:
            probe.bind(('127.0.0.1', 0))
            self.port = probe.getsockname()[1]
        self.env = dict(os.environ,
                        G1_CONSOLE_WORKSPACE=str(self.root), G1_CONSOLE_PYTHON=sys.executable,
                        G1_CONSOLE_PORT=str(self.port), ROS_DOMAIN_ID='198',
                        AMENT_PREFIX_PATH='/longan/install/plan_interfaces', G1_PROCESS_OWNER='test-owner')
        self.script = Path(__file__).with_name('run_jiarun_console.sh')

    def tearDown(self):
        self.directory.cleanup()

    def run_entry(self, *arguments):
        return subprocess.run(['bash', str(self.script), *arguments], env=self.env,
                              text=True, capture_output=True, timeout=5)

    def test_check_only_does_not_start_console(self):
        result = self.run_entry('--check-only')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(result.stdout, '')

    def test_check_config_allows_old_console_port_without_starting_a_second_server(self):
        with socket.socket() as existing:
            existing.bind(('127.0.0.1', self.port))
            existing.listen()
            result = self.run_entry('--check-config')
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(result.stdout, '')
            self.assertNotEqual(self.run_entry('--check-only').returncode, 0)

    def test_console_reuses_package_without_replacing_longan_overlay(self):
        result = self.run_entry()
        self.assertEqual(result.returncode, 0, result.stderr)
        value = json.loads(result.stdout)
        self.assertEqual(value['argv'], ['--profile', str(self.share / 'config/observe.yaml'),
                                        '--port', str(self.port), '--web-root',
                                        str(self.share / 'web/dist'), '--disable-goals'])
        self.assertEqual(value['domain'], '198')
        self.assertEqual(value['owner'], 'test-owner')
        self.assertEqual(value['ament'], str(self.root / 'install/g1_console') + ':/longan/install/plan_interfaces')

    def test_actuate_explicitly_enables_goal_writes(self):
        self.env['G1_CONSOLE_ENABLE_GOALS'] = 'true'
        result = self.run_entry()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)['argv'][-1], '--enable-goals')

    def test_no_actuate_overrides_profile_that_enabled_goals(self):
        (self.share / 'config/observe.yaml').write_text('goals: {enabled: true}\n')
        self.env['G1_CONSOLE_ENABLE_GOALS'] = 'false'
        result = self.run_entry()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)['argv'][-1], '--disable-goals')

    def test_independent_artifact_install_is_supported(self):
        artifact = self.root / 'artifact-install'
        (self.root / 'install').rename(artifact)
        self.env['G1_CONSOLE_INSTALL_ROOT'] = str(artifact)
        result = self.run_entry('--check-only')
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_invalid_goal_mode_fails_before_server(self):
        self.env['G1_CONSOLE_ENABLE_GOALS'] = 'automatic'
        result = self.run_entry()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('must be true or false', result.stderr)
        self.assertEqual(result.stdout, '')

    def test_occupied_port_is_preserved_and_no_console_is_started(self):
        with socket.socket() as existing:
            existing.bind(('127.0.0.1', self.port))
            existing.listen()
            result = self.run_entry()
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('already occupied', result.stderr)
            self.assertEqual(result.stdout, '')
            with socket.create_connection(('127.0.0.1', self.port), timeout=1):
                connection, _ = existing.accept()
                connection.close()

    def test_missing_web_assets_are_reported_before_start(self):
        (self.share / 'web/dist/index.html').unlink()
        result = self.run_entry('--check-only')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Missing local console file', result.stderr)


if __name__ == '__main__':
    unittest.main()
