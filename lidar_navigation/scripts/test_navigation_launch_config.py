"""Check goal ownership and socket claiming without starting ROS or SDK nodes."""
import importlib.util
import os
from pathlib import Path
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
        cls.navigation = load_launch('checked_navigation_launch', root / 'g1_navigation_bringup/launch/navigation.launch.py')
        cls.bridge = load_launch('checked_bridge_launch', root / 'navigation_bridge/launch/navigation_bridge.launch.py')
        cls.fusion = load_launch('checked_fusion_launch', root / 'g1_navigation_bringup/launch/fusion.launch.py')

    def nodes(self, codex, backend='classic'):
        context = LaunchContext()
        context.launch_configurations.update(codex_adapter=str(codex).lower(), navigation_backend=backend)
        with patch.object(self.navigation, 'get_package_share_directory', side_effect=lambda name: '/unused/' + name), \
                patch.object(self.navigation, 'Node', side_effect=lambda **kwargs: SimpleNamespace(**kwargs)), \
                patch.object(self.navigation, 'IncludeLaunchDescription', return_value=SimpleNamespace(executable='legacy_include')):
            return {node.executable: node for node in self.navigation._navigation_nodes(context)}

    def test_codex_uses_the_single_native_queue_and_controller(self):
        nodes = self.nodes(True)
        self.assertTrue(nodes['waypoint_queue'].parameters[0]['codex_adapter'])
        for executable in ('global_planning', 'forward_path_tracking'):
            flags = nodes[executable].parameters[-1]
            self.assertNotIn('fusion_mode', flags)
            self.assertTrue(flags['queue.enabled'])
        self.assertTrue(nodes['relative_goal_bridge'].parameters[0]['relative_goal.output_observation_stamp'])

    def test_queue_store_path_comes_from_the_owning_shell_entry(self):
        with patch.dict(os.environ, {'G1_QUEUE_STORE': '/tmp/owned/runtime/goal_queue.json'}):
            self.assertEqual(self.nodes(True)['waypoint_queue'].parameters[0]['queue.store_path'],
                             '/tmp/owned/runtime/goal_queue.json')
        with patch.dict(os.environ, {}):
            os.environ.pop('G1_QUEUE_STORE', None)
            self.assertEqual(self.nodes(True)['waypoint_queue'].parameters[0]['queue.store_path'], '')

    def test_standalone_classic_enables_queue_and_observation_stamp_fence(self):
        nodes = self.nodes(False)
        self.assertFalse(nodes['waypoint_queue'].parameters[0]['codex_adapter'])
        for executable in ('global_planning', 'forward_path_tracking'):
            flags = nodes[executable].parameters[-1]
            self.assertNotIn('fusion_mode', flags)
            self.assertTrue(flags['queue.enabled'])
        self.assertTrue(nodes['relative_goal_bridge'].parameters[0]['relative_goal.output_observation_stamp'])

    def test_legacy_does_not_acquire_queue_or_codex_goal_owner(self):
        nodes = self.nodes(False, 'legacy')
        self.assertNotIn('waypoint_queue', nodes)
        self.assertFalse(nodes['global_planning'].parameters[-1]['queue.enabled'])
        with self.assertRaises(ValueError):
            self.nodes(True, 'legacy')

    def test_codex_launch_retains_sdk_manual_priority_with_native_execution(self):
        with patch.object(self.fusion, 'get_package_share_directory', side_effect=lambda name: '/unused/' + name):
            launch = self.fusion.generate_launch_description()
        includes = [dict(action.launch_arguments) for action in launch.entities
                    if isinstance(action, self.fusion.IncludeLaunchDescription)]
        self.assertIn({'codex_adapter': 'true', 'navigation_backend': 'classic'}, includes)
        # The actuator bridge is no longer part of this tree: it runs as the
        # owner's companion so it survives localization restarts.
        self.assertNotIn({'fusion_mode': 'true'}, includes)
        entry = (Path(__file__).with_name('fusion_control.sh')).read_text()
        self.assertIn('--companion "ros2 launch navigation_bridge navigation_bridge.launch.py fusion_mode:=true"', entry)

    def test_duplicate_bridge_pair_does_not_acquire_same_launch_socket(self):
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / 'bridge.sock')
            lease = self.bridge._claim_bridge_socket(path)
            try:
                with self.assertRaises((BlockingIOError, OSError)):
                    self.bridge._claim_bridge_socket(path)
            finally:
                lease.close()

    def test_managed_console_inherits_owner_and_stops_with_the_launch(self):
        with patch.object(self.fusion, 'get_package_share_directory', side_effect=lambda name: '/unused/' + name), \
                patch.object(self.fusion, 'ExecuteProcess', wraps=self.fusion.ExecuteProcess) as execute:
            self.fusion.generate_launch_description()
        arguments = execute.call_args.kwargs
        self.assertEqual(arguments['name'], 'jiarun_console')
        self.assertEqual(arguments['cmd'][0], 'bash')
        self.assertNotIn('env', arguments)
        self.assertEqual(len(arguments['on_exit']), 1)
        context = LaunchContext()
        context.launch_configurations['console'] = 'true'
        self.assertTrue(arguments['condition'].evaluate(context))
        context.launch_configurations['console'] = 'false'
        self.assertFalse(arguments['condition'].evaluate(context))
        with patch.dict(os.environ, G1_CONSOLE_LAUNCHER='/workspace/scripts/run_jiarun_console.sh'):
            self.assertEqual(arguments['cmd'][1].perform(context), '/workspace/scripts/run_jiarun_console.sh')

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
