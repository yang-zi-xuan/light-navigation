"""Installation checks use temporary files only, without ROS or SDK nodes."""
import importlib.util
from pathlib import Path
import tempfile
import unittest


spec = importlib.util.spec_from_file_location(
    'check_navigation_install', Path(__file__).with_name('check_navigation_install.py'))
check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(check)


class NavigationInstallTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='navigation_install_test_')
        self.addCleanup(self.temporary.cleanup)
        self.prefix = Path(self.temporary.name)
        self.packages = set()
        self.prefixes = {}

    def install(self, actuate, isolated=False):
        for package, (executables, launches) in check.requirements(actuate).items():
            self.packages.add(package)
            prefix = self.prefix/package if isolated else self.prefix
            self.prefixes[package] = prefix
            for executable in executables:
                path = prefix/'lib'/package/executable
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text('#!/bin/sh\nexit 0\n')
                path.chmod(0o755)
            for launch in launches:
                path = prefix/'share'/package/'launch'/launch
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text('# fixture\n')

        for package, names in check.configuration(actuate).items():
            for name in names:
                path = self.prefixes[package]/'share'/package/'config'/name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text('# fixture\n')

    def get_prefix(self, package):
        if package not in self.packages:
            raise LookupError(package)
        return str(self.prefixes[package])

    def test_complete_install_passes(self):
        self.install(True)
        self.assertEqual(check.check_install(True, self.get_prefix), [])

    def test_local_package_prefixes_pass_with_external_ros_system_packages(self):
        self.install(True, isolated=True)
        for package in ('launch', 'launch_ros'):
            self.prefixes[package] = self.prefix
        self.assertEqual(check.check_install(True, self.get_prefix, self.prefix), [])

    def test_external_same_name_navigation_bridge_is_rejected(self):
        self.install(True, isolated=True)
        external = self.prefix/'other_workspace/install/navigation_bridge'
        self.prefixes['navigation_bridge'] = external
        errors = check.check_install(True, self.get_prefix, self.prefix)
        self.assertEqual(len(errors), 1)
        self.assertIn('navigation_bridge', errors[0])
        self.assertIn(str(external), errors[0])
        self.assertIn('应使用本工作区', errors[0])

    def test_missing_navigation_bridge_reports_package(self):
        self.install(True)
        self.packages.remove('navigation_bridge')
        self.assertEqual(check.check_install(True, self.get_prefix), ['缺少 ROS 包：navigation_bridge'])

    def test_missing_executable_reports_exact_path(self):
        self.install(True)
        path = self.prefix/'lib/navigation_bridge/navigation_bridge_sdk_node'
        path.unlink()
        self.assertEqual(check.check_install(True, self.get_prefix), ['缺少可执行文件：' + str(path)])

    @unittest.skipUnless(__import__('os').name == 'posix', 'uses POSIX executable mode bits')
    def test_non_executable_file_is_rejected(self):
        self.install(True)
        path = self.prefix/'lib/mpc_tracking/forward_path_tracking'
        path.chmod(0o644)
        self.assertEqual(check.check_install(True, self.get_prefix), ['文件不可执行：' + str(path)])

    def test_missing_launch_reports_exact_path(self):
        self.install(True)
        path = self.prefix/'share/g1_navigation_bringup/launch/fusion.launch.py'
        path.unlink()
        self.assertEqual(check.check_install(True, self.get_prefix), ['缺少 launch 文件：' + str(path)])

    def test_passive_install_requires_only_the_camera_launch(self):
        self.install(False)
        self.assertEqual(check.check_install(False, self.get_prefix), [])
        self.assertNotIn('mpc_tracking', check.requirements(False))
        self.assertNotIn('navigation_bridge', check.requirements(False))
        self.assertEqual(check.requirements(False)['g1_navigation_bringup'], ((), ('fusion.launch.py',)))

    def test_motion_install_requires_the_calibrated_bridge(self):
        self.install(True)
        path = self.prefix/'share/navigation_bridge/config/navigation_bridge.yaml'
        path.unlink()
        self.assertEqual(check.check_install(True, self.get_prefix), ['缺少配置文件：' + str(path)])


if __name__ == '__main__':
    unittest.main()
