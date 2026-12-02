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

    def get_prefix(self, package):
        if package not in self.packages:
            raise LookupError(package)
        return str(self.prefixes[package])

    def test_complete_install_passes(self):
        self.install(True)
        self.assertEqual(check.check_install(True, self.get_prefix), [])

    def test_local_package_prefixes_pass_with_external_ros_system_packages(self):
        self.install(True, isolated=True)
        for package in ('launch', 'launch_ros', 'rclcpp_components'):
            # ROS underlay packages are allowed outside the local install.
            self.prefixes[package] = self.prefix
        container = self.prefix/'lib/rclcpp_components/component_container_mt'
        container.parent.mkdir(parents=True)
        container.write_text('#!/bin/sh\nexit 0\n')
        container.chmod(0o755)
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
        path = self.prefix/'lib/navigation_bridge/waypoint_queue'
        path.unlink()
        self.assertEqual(check.check_install(True, self.get_prefix), ['缺少可执行文件：' + str(path)])

    def test_non_executable_file_is_rejected(self):
        self.install(True)
        path = self.prefix/'lib/gcopter/global_planning'
        path.chmod(0o644)
        self.assertEqual(check.check_install(True, self.get_prefix), ['文件不可执行：' + str(path)])

    def test_missing_launch_reports_exact_path(self):
        self.install(True)
        path = self.prefix/'share/g1_navigation_bringup/launch/navigation.launch.py'
        path.unlink()
        self.assertEqual(check.check_install(True, self.get_prefix), ['缺少 launch 文件：' + str(path)])

    def test_official_controller_needs_its_parameter_files_and_the_arm_outlet(self):
        self.install(True)
        self.assertEqual(check.check_install(True, self.get_prefix, controller='custom'), [])
        bridge = self.prefix/'share/navigation_bridge/config/navigation_bridge_official.yaml'
        model = self.prefix/'share/navigation_bridge/config/g1_arm_model.json'
        tracking = self.prefix/'share/mpc_tracking/config/forward_tracking_official.yaml'
        arm = self.prefix/'lib/navigation_bridge/g1_arm_sdk_node'
        self.assertCountEqual(check.check_install(True, self.get_prefix, controller='official'),
                              ['缺少可执行文件：' + str(arm), '缺少配置文件：' + str(bridge),
                               '缺少配置文件：' + str(model), '缺少配置文件：' + str(tracking)])
        for path in (bridge, model, tracking):
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('# fixture\n')
        arm.write_text('#!/bin/sh\nexit 0\n')
        arm.chmod(0o755)
        self.assertEqual(check.check_install(True, self.get_prefix, controller='official'), [])
        self.assertNotIn('g1_arm_sdk_node', check.requirements(True, 'custom')['navigation_bridge'][0])
        # Observation mode starts no outlet and needs none of them.
        self.assertEqual(check.configuration(False, 'official'), {})

    def test_sonic_only_needs_the_ros_adapter_in_either_output_mode(self):
        for actuate in (False, True):
            executables, launches = check.requirements(actuate, 'sonic')['navigation_bridge']
            self.assertIn('navigation_bridge_node', executables)
            self.assertIn('navigation_bridge.launch.py', launches)
            self.assertNotIn('navigation_bridge_sdk_node', executables)
            self.assertNotIn('g1_arm_sdk_node', executables)
        self.assertEqual(set(check.requirements(True, 'sonic')), {'launch', 'launch_ros', 'navigation_bridge'})
        self.assertEqual(check.configuration(True, 'sonic'),
                         {'navigation_bridge': ('navigation_bridge.yaml', 'g1_arm_model.json')})
        self.assertEqual(check.configuration(False, 'sonic'), {'mpc_tracking': ('forward_tracking_sonic.yaml',)})
        radar = check.requirements(False, 'sonic', radar_only=True)
        self.assertIn('point_lio_enhance', radar)
        self.assertIn('waypoint_queue', radar['navigation_bridge'][0])
        self.assertNotIn('navigation_bridge_node', radar['navigation_bridge'][0])
        self.assertNotIn('navigation_bridge.launch.py', radar['navigation_bridge'][1])

    def test_passive_install_does_not_require_sdk_but_requires_native_queue(self):
        self.install(False)
        self.assertEqual(check.check_install(False, self.get_prefix), [])
        active_errors = check.check_install(True, self.get_prefix)
        self.assertTrue(any('navigation_bridge_sdk_node' in error for error in active_errors))
        path = self.prefix/'lib/navigation_bridge/relative_goal_bridge'
        path.unlink()
        self.assertEqual(check.check_install(False, self.get_prefix), ['缺少可执行文件：' + str(path)])


if __name__ == '__main__':
    unittest.main()
