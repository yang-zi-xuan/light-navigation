"""Check goal ownership and socket claiming without starting ROS or SDK nodes."""
import importlib.util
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

    def nodes(self, fusion, backend='classic'):
        context = LaunchContext()
        context.launch_configurations.update(fusion_mode=str(fusion).lower(), navigation_backend=backend)
        with patch.object(self.navigation, 'get_package_share_directory', side_effect=lambda name: '/unused/' + name), \
                patch.object(self.navigation, 'Node', side_effect=lambda **kwargs: SimpleNamespace(**kwargs)), \
                patch.object(self.navigation, 'IncludeLaunchDescription', return_value=SimpleNamespace(executable='legacy_include')):
            return {node.executable: node for node in self.navigation._navigation_nodes(context)}

    def test_fusion_has_one_owned_goal_chain_and_retains_control_epoch_mode(self):
        nodes = self.nodes(True)
        self.assertNotIn('waypoint_queue', nodes)
        for executable in ('global_planning', 'forward_path_tracking'):
            flags = nodes[executable].parameters[-1]
            self.assertTrue(flags['fusion_mode'])
            self.assertFalse(flags['queue.enabled'])
        self.assertFalse(nodes['relative_goal_bridge'].parameters[0]['relative_goal.output_observation_stamp'])

    def test_standalone_classic_enables_queue_and_observation_stamp_fence(self):
        nodes = self.nodes(False)
        self.assertIn('waypoint_queue', nodes)
        for executable in ('global_planning', 'forward_path_tracking'):
            flags = nodes[executable].parameters[-1]
            self.assertFalse(flags['fusion_mode'])
            self.assertTrue(flags['queue.enabled'])
        self.assertTrue(nodes['relative_goal_bridge'].parameters[0]['relative_goal.output_observation_stamp'])

    def test_legacy_does_not_acquire_queue_or_fusion_goal_owner(self):
        nodes = self.nodes(False, 'legacy')
        self.assertNotIn('waypoint_queue', nodes)
        self.assertFalse(nodes['global_planning'].parameters[-1]['queue.enabled'])
        with self.assertRaises(ValueError):
            self.nodes(True, 'legacy')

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
