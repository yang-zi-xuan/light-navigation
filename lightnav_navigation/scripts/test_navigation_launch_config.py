"""Check goal ownership and socket claiming without starting ROS or SDK nodes."""
import importlib.util
import os
from pathlib import Path
import shlex
import socket
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

try:
    from launch import LaunchContext
except ImportError:
    LaunchContext = None


def load_launch(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@unittest.skipIf(LaunchContext is None, 'requires sourced ROS launch libraries')
class NavigationLaunchConfigTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(__file__).resolve().parents[1] / 'src/g1_navigation'
        cls.bridge = load_launch('checked_bridge_launch', root / 'navigation_bridge/launch/navigation_bridge.launch.py')
        cls.fusion = load_launch('checked_fusion_launch', root / 'g1_navigation_bringup/launch/fusion.launch.py')

    def test_lightnav_starts_one_tracker_only_in_the_explicit_motion_mode(self):
        context = LaunchContext()
        context.launch_configurations.update(actuate='false')
        self.assertEqual(self.fusion._tracker_nodes(context), [])
        context.launch_configurations['actuate'] = 'true'
        with patch.dict(os.environ, {'G1_CONTROLLER': 'custom'}), \
                patch.object(self.fusion.os.path, 'lexists', return_value=True), \
                patch.object(self.fusion, 'get_package_share_directory', side_effect=lambda name: '/unused/' + name), \
                patch.object(self.fusion, 'Node', side_effect=lambda **kwargs: SimpleNamespace(**kwargs)), \
                patch.object(self.fusion, 'RegisterEventHandler', return_value=None), \
                patch.object(self.fusion, 'OnProcessExit', return_value=None):
            _, tracker, diagnostics = self.fusion._tracker_nodes(context)
        self.assertEqual(tracker.executable, 'forward_path_tracking')
        self.assertFalse(hasattr(tracker, 'prefix'))
        self.assertEqual(diagnostics.executable, 'navigation_diagnostics.py')
        self.assertEqual(shlex.split(diagnostics.prefix), [
            '/usr/bin/python3', '/usr/local/lib/astra-cpu-scheduler/scheduler.py', 'run', 'background', '--'])

    def test_official_controller_cannot_start_lightnav_or_the_outlet(self):
        context = LaunchContext()
        context.launch_configurations.update(actuate='true')
        with patch.dict(os.environ, {'G1_CONTROLLER': 'official'}):
            with self.assertRaises(ValueError):
                self.fusion._tracker_nodes(context)
            with self.assertRaises(RuntimeError):
                self.bridge.selected_controller()

    def test_optional_pocket_nodes_are_independent_of_the_motor_mode(self):
        context = LaunchContext()
        context.launch_configurations.update(pocket3_config='', pocket4_config='', actuate='false')
        self.assertEqual(self.fusion._pocket_nodes(context), [])
        context.launch_configurations['pocket4_config'] = '/pocket4.yaml'
        with patch.object(self.fusion, 'Node', side_effect=lambda **kwargs: SimpleNamespace(**kwargs)), \
                patch.object(self.fusion.os.path, 'lexists', side_effect=(False, True, True)):
            self.assertEqual([x.executable for x in self.fusion._pocket_nodes(context)], ['pocket4_node'])
            context.launch_configurations['pocket3_config'] = '/pocket3.yaml'
            nodes = self.fusion._pocket_nodes(context)
        self.assertEqual([x.executable for x in nodes], ['pocket3_node', 'pocket4_node'])
        self.assertEqual([x.arguments for x in nodes], [['--config', '/pocket3.yaml'], ['--config', '/pocket4.yaml']])
        self.assertTrue(all(x.package == 'sensor_hub' and x.respawn for x in nodes))
        for node in nodes:
            self.assertEqual(shlex.split(node.prefix), [
                '/usr/bin/python3', '/usr/local/lib/astra-cpu-scheduler/scheduler.py', 'run', 'phone', '--'])

    def test_no_prefix_when_scheduler_is_not_installed(self):
        with patch.dict(os.environ, {'G1_FUSION_CPU_SCHEDULER': ''}), \
                patch.object(self.fusion.os.path, 'lexists', return_value=False):
            self.assertIsNone(self.fusion._cpu_prefix('phone'))
            self.assertIsNone(self.fusion._cpu_prefix('background'))

    def test_launcher_scheduler_applies_unprivileged_diagnostics_priority(self):
        scheduler = '/home/unitree/Astra Navigation/operations/cpu_scheduler/scheduler.py'
        with patch.dict(os.environ, {'G1_FUSION_CPU_SCHEDULER': scheduler}), \
                patch.object(self.fusion.os.path, 'lexists', return_value=False):
            self.assertEqual(shlex.split(self.fusion._cpu_prefix('background')),
                             ['/usr/bin/python3', scheduler, 'run', 'background', '--'])

    def bridge_values(self, name):
        import yaml
        path = Path(__file__).resolve().parents[1] / 'src/g1_navigation/navigation_bridge/config' / name
        with path.open(encoding='utf-8') as stream:
            return yaml.safe_load(stream)['/**']['ros__parameters']

    def test_custom_controller_outlet_command_is_unchanged_and_names_no_sink(self):
        command = self.bridge.sdk_command('/sdk', self.bridge_values('navigation_bridge.yaml'), True)
        self.assertEqual(command, ['/sdk', '--socket', '/tmp/g1_navigation_bridge.sock', '--domain', '0',
                                   '--interface', 'eth0', '--topic', 'rt/vln/stick', '--timeout', '0.2',
                                   '--fusion', 'true', '--remote-topic', 'rt/wirelesscontroller'])


    def test_duplicate_bridge_pair_does_not_acquire_same_launch_socket(self):
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / 'bridge.sock')
            lease = self.bridge._claim_bridge_socket(path)
            try:
                with self.assertRaises((BlockingIOError, OSError)):
                    self.bridge._claim_bridge_socket(path)
            finally:
                lease.close()


    def test_existing_socket_is_preserved_and_remains_usable(self):
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / 'bridge.sock')
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as receiver:
                receiver.bind(path)
                receiver.settimeout(1)
                with self.assertRaises(RuntimeError):
                    self.bridge._claim_bridge_socket(path)
                with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sender:
                    sender.sendto(b'original owner', path)
                self.assertEqual(receiver.recv(128), b'original owner')


if __name__ == '__main__':
    unittest.main()
