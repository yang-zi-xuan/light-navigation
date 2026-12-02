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

    def test_optional_pocket_nodes_are_independent_of_the_motor_mode(self):
        context = LaunchContext()
        context.launch_configurations.update(pocket3_config='', pocket4_config='', actuate='false')
        self.assertEqual(self.fusion._pocket_nodes(context), [])
        context.launch_configurations['pocket4_config'] = '/pocket4.yaml'
        with patch.object(self.fusion, 'Node', side_effect=lambda **kwargs: SimpleNamespace(**kwargs)):
            self.assertEqual([x.executable for x in self.fusion._pocket_nodes(context)], ['pocket4_node'])
            context.launch_configurations['pocket3_config'] = '/pocket3.yaml'
            nodes = self.fusion._pocket_nodes(context)
        self.assertEqual([x.executable for x in nodes], ['pocket3_node', 'pocket4_node'])
        self.assertEqual([x.arguments for x in nodes], [['--config', '/pocket3.yaml'], ['--config', '/pocket4.yaml']])
        self.assertTrue(all(x.package == 'sensor_hub' and x.respawn for x in nodes))

    def bridge_values(self, name):
        import yaml
        path = Path(__file__).resolve().parents[1] / 'src/g1_navigation/navigation_bridge/config' / name
        with path.open(encoding='utf-8') as stream:
            return yaml.safe_load(stream)['/**']['ros__parameters']

    def test_sonic_shadow_starts_only_the_daemon_and_ros_adapter(self):
        values = self.bridge_values('navigation_bridge.yaml')
        with patch.dict(os.environ, {'G1_WORKSPACE_ROOT': '/repo', 'G1_SONIC_ACTUATE': 'false',
                                     'G1_SONIC_NO_DRY_RUN': 'true',
                                     'G1_SONIC_SOCKET': '/tmp/isolated-sonic.sock'}, clear=True), \
                patch.object(self.bridge, 'ExecuteProcess', side_effect=lambda **kw: SimpleNamespace(**kw)), \
                patch.object(self.bridge, 'Node', side_effect=lambda **kw: SimpleNamespace(**kw)), \
                patch.object(self.bridge, 'OnProcessExit', return_value=None), \
                patch.object(self.bridge, 'RegisterEventHandler', return_value=None):
            actions = self.bridge._start_sonic('/config.yaml', values, True)
        daemon, node = actions[-2:]
        self.assertEqual(daemon.cmd[0], '/repo/sonic_g1/build/sonic_planner')
        self.assertIn('--shadow', daemon.cmd)
        self.assertNotIn('--run', daemon.cmd)
        self.assertNotIn('--no-dry-run', daemon.cmd)
        self.assertEqual(node.executable, 'navigation_bridge_node')
        self.assertTrue(node.parameters[-1]['sonic.enabled'])
        self.assertEqual(node.parameters[-1]['sonic.socket_path'], '/tmp/isolated-sonic.sock')

    def test_sonic_standing_launch_only_requests_takeover_for_an_explicit_operator_start(self):
        env = {'G1_WORKSPACE_ROOT': '/repo', 'G1_SONIC_ACTUATE': 'true',
               'G1_SONIC_ARM_MODEL': '/site/hand.json'}
        with patch.object(self.bridge, 'ExecuteProcess', side_effect=lambda **kw: SimpleNamespace(**kw)), \
                patch.object(self.bridge, 'Node', side_effect=lambda **kw: SimpleNamespace(**kw)), \
                patch.object(self.bridge, 'OnProcessExit', return_value=None), \
                patch.object(self.bridge, 'RegisterEventHandler', return_value=None):
            for extra in ({}, {'G1_SONIC_NO_DRY_RUN': 'true'}, {'G1_SONIC_QUALIFICATION': '/site/acceptance.json',
                                                               'G1_END_EFFECTOR': 'dex3'}):
                with self.subTest(extra=extra), patch.dict(os.environ, {**env, **extra}, clear=True):
                    daemon = self.bridge._start_sonic('/config.yaml', self.bridge_values('navigation_bridge.yaml'), True)[-2]
                    self.assertIn('--run', daemon.cmd)
                    self.assertEqual('--no-dry-run' in daemon.cmd, extra.get('G1_SONIC_NO_DRY_RUN') == 'true')
                    self.assertNotIn('--release-motion', daemon.cmd)
                    takeover = self.bridge._start_sonic('/config.yaml', self.bridge_values('navigation_bridge.yaml'),
                                                        True, takeover=True)[-2]
                    self.assertIn('--release-motion', takeover.cmd)
                    self.assertEqual(takeover.output, 'both')
                    self.assertIn('--pdeathsig TERM', takeover.prefix)
                    self.assertEqual(daemon.cmd[daemon.cmd.index('--arm-geometry')+1], '/site/hand.json')
                    self.assertEqual(daemon.cmd[daemon.cmd.index('--end-effector')+1],
                                     extra.get('G1_END_EFFECTOR', 'inspire_dfq'))
                    if 'G1_SONIC_QUALIFICATION' in extra:
                        self.assertEqual(daemon.cmd[daemon.cmd.index('--standing-qualification')+1], '/site/acceptance.json')
                    else:
                        self.assertNotIn('--standing-qualification', daemon.cmd)

        with patch.dict(os.environ, {'G1_WORKSPACE_ROOT': '/repo', 'G1_SONIC_ACTUATE': 'false'}, clear=True):
            with self.assertRaisesRegex(ValueError, 'requires a live SONIC'):
                self.bridge._start_sonic('/cfg.yaml', {}, True, takeover=True)
        self.assertEqual(self.bridge._motion_exited(SimpleNamespace(returncode=1),
                                                   SimpleNamespace(is_shutdown=True)), [])
        with patch.dict(os.environ, {}, clear=True):
            actions = self.bridge._motion_exited(SimpleNamespace(returncode=17), SimpleNamespace(is_shutdown=False))
            self.assertEqual(len(actions), 1)
            self.assertEqual(os.environ['G1_SONIC_CHILD_EXIT_CODE'], '17')

    def test_custom_controller_outlet_command_is_unchanged_and_names_no_sink(self):
        command = self.bridge.sdk_command('/sdk', self.bridge_values('navigation_bridge.yaml'), True, 'custom')
        self.assertEqual(command, ['/sdk', '--socket', '/tmp/g1_navigation_bridge.sock', '--domain', '0',
                                   '--interface', 'eth0', '--topic', 'rt/vln/stick', '--timeout', '0.2',
                                   '--fusion', 'true', '--remote-topic', 'rt/wirelesscontroller'])

    def test_official_controller_outlet_gets_the_same_scales_as_the_ros_encoder(self):
        values = self.bridge_values('navigation_bridge_official.yaml')
        command = self.bridge.sdk_command('/sdk', values, True, 'official')
        options = dict(zip(command[1::2], command[2::2]))
        self.assertEqual(options['--sink'], 'loco')
        encoder = values['encoder']
        self.assertEqual(float(options['--loco-deadband']), 0.0)
        for option, key in (('--loco-forward', 'forward_speed_mps'), ('--loco-backward', 'backward_speed_mps'),
                            ('--loco-lateral', 'lateral_speed_mps'), ('--loco-yaw', 'yaw_speed_rad_s')):
            self.assertEqual(float(options[option]), encoder[key])
        self.assertEqual(options['--loco-walking-fsm'], '500,501,801,802')
        self.assertNotIn('--loco-walking-modes', options)
        self.assertNotIn('--loco-arm-only-fsm', options)
        self.assertNotIn('--loco-arm-only-modes', options)
        self.assertEqual(options['--loco-auto-arm-mode'], 'true')
        # A command must outlive the interval between two commands, or the robot stutters.
        self.assertGreater(float(options['--loco-duration']), 2.0 / float(options['--loco-send-rate']))
        values['loco']['walking_fsm_modes'] = [0, 3]
        self.assertIn('--loco-walking-modes', self.bridge.sdk_command('/sdk', values, True, 'official'))
        values['loco']['auto_arm_mode'] = False
        command = self.bridge.sdk_command('/sdk', values, True, 'official')
        self.assertEqual(dict(zip(command[1::2], command[2::2]))['--loco-auto-arm-mode'], 'false')

    def test_upper_body_qualification_does_not_extend_velocity_states(self):
        values = self.bridge_values('navigation_bridge_official.yaml')
        values['loco']['walking_fsm_ids'] = [500, 501, 801]
        values['loco']['arm_only_fsm_ids'] = [802]
        values['loco']['arm_only_fsm_modes'] = [0]
        command = self.bridge.sdk_command('/sdk', values, True, 'official')
        options = dict(zip(command[1::2], command[2::2]))
        self.assertEqual(options['--loco-arm-only-fsm'], '802')
        self.assertEqual(options['--loco-arm-only-modes'], '0')
        self.assertEqual(options['--loco-walking-fsm'], '500,501,801')
        values['loco']['arm_only_fsm_ids'] = []
        self.assertNotIn('--loco-arm-only-fsm', self.bridge.sdk_command('/sdk', values, True, 'official'))

    def test_outlet_parameters_must_match_the_selected_controller(self):
        with self.assertRaises(RuntimeError):
            self.bridge.sdk_command('/sdk', self.bridge_values('navigation_bridge_official.yaml'), True, 'custom')
        with self.assertRaises(RuntimeError):
            self.bridge.sdk_command('/sdk', self.bridge_values('navigation_bridge.yaml'), True, 'official')
        self.assertEqual(self.bridge.selected_controller({}), 'custom')
        self.assertEqual(self.bridge.selected_controller({'G1_CONTROLLER': 'official'}), 'official')
        with self.assertRaises(RuntimeError):
            self.bridge.selected_controller({'G1_CONTROLLER': 'vendor'})

    def test_arm_outlet_command_follows_the_end_effector_and_the_navigation_socket(self):
        values = self.bridge_values('navigation_bridge_official.yaml')
        command = self.bridge.arm_command('/arm', '/share/g1_arm_model.json', values, 'dex3')
        self.assertEqual(command, ['/arm', '--socket', '/tmp/g1_arm_outlet.sock',
                                   '--status-socket', '/tmp/g1_navigation_bridge.sock',
                                   '--model', '/share/g1_arm_model.json', '--end-effector', 'dex3',
                                   '--admission-mode', 'integration',
                                   '--domain', '0', '--interface', 'eth0'])
        dfq = self.bridge.arm_command('/arm', '/share/g1_arm_model.json', values, 'inspire_dfq')
        self.assertEqual(dfq[dfq.index('--end-effector') + 1], 'inspire_dfq')
        with self.assertRaises(RuntimeError):
            self.bridge.arm_command('/arm', '/share/g1_arm_model.json', values, 'gripper')
        self.assertNotEqual(self.bridge.ARM_SOCKET, values['ipc']['socket_path'])

    def test_arm_admission_mode_is_explicit_and_defaults_to_qualified(self):
        values = self.bridge_values('navigation_bridge_official.yaml')
        values.pop('arm_sdk')
        command = self.bridge.arm_command('/arm', '/model', values, 'inspire_dfq')
        self.assertEqual(command[command.index('--admission-mode') + 1], 'qualified')
        values['arm_sdk'] = {'admission_mode': 'bypass'}
        with self.assertRaises(RuntimeError):
            self.bridge.arm_command('/arm', '/model', values, 'inspire_dfq')

    def started(self, **environment):
        """Process command lines the outlet launch would start for one environment."""
        context = LaunchContext()
        context.launch_configurations.update(fusion_mode='true', parameters='')
        share = Path(__file__).resolve().parents[1] / 'src/g1_navigation/navigation_bridge'
        commands = []

        def process(**arguments):
            commands.append(arguments)
            return SimpleNamespace(**arguments)
        clean = {key: value for key, value in os.environ.items() if not key.startswith('G1_')}
        with patch.dict(os.environ, dict(clean, **environment), clear=True), \
                patch.object(self.bridge, 'get_package_share_directory', return_value=str(share)), \
                patch.object(self.bridge, 'get_package_prefix', return_value='/prefix'), \
                patch.object(self.bridge, '_claim_bridge_socket',
                             side_effect=lambda path: SimpleNamespace(close=lambda: None, path=path)) as claim, \
                patch.object(self.bridge, 'ExecuteProcess', side_effect=process), \
                patch.object(self.bridge, 'Node', side_effect=lambda **arguments: SimpleNamespace(**arguments)), \
                patch.object(self.bridge, 'RegisterEventHandler', side_effect=lambda handler: handler), \
                patch.object(self.bridge, 'OnShutdown', side_effect=lambda **arguments: SimpleNamespace(**arguments)), \
                patch.object(self.bridge, 'OnProcessExit', side_effect=lambda **arguments: SimpleNamespace(**arguments)):
            self.bridge._start_processes(context)
        return commands, [call.args[0] for call in claim.call_args_list]

    def test_arm_outlet_starts_only_with_the_official_controller_and_restarts_alone(self):
        commands, claimed = self.started()
        self.assertEqual([Path(item['cmd'][0]).name for item in commands], ['navigation_bridge_sdk_node'])
        self.assertEqual(claimed, ['/tmp/g1_navigation_bridge.sock'])
        self.assertNotIn('respawn', commands[0])

        commands, claimed = self.started(G1_CONTROLLER='official', G1_END_EFFECTOR='dex3',
                                         G1_WORKSPACE_ROOT='/absent-ik-test-workspace')
        self.assertEqual([Path(item['cmd'][0]).name for item in commands],
                         ['navigation_bridge_sdk_node', 'g1_arm_sdk_node'])
        self.assertEqual(claimed, ['/tmp/g1_navigation_bridge.sock', '/tmp/g1_arm_outlet.sock'])
        self.assertIn('loco', commands[0]['cmd'])
        arm = commands[1]
        self.assertTrue(arm['respawn'], 'a crashed arm outlet must come back to hand the arms over')
        self.assertEqual(arm['cmd'][arm['cmd'].index('--end-effector') + 1], 'dex3')
        self.assertTrue(arm['cmd'][arm['cmd'].index('--model') + 1].endswith('config/g1_arm_model.json'))
        self.assertTrue(Path(arm['cmd'][arm['cmd'].index('--model') + 1]).is_file())

    def test_official_launch_starts_the_ik_planner_and_configures_dfq_gravity(self):
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as folder:
            base = Path(folder) / '.runtime/unitree-arm-ik'
            python = base / 'env/bin/python'
            python.parent.mkdir(parents=True)
            python.touch()
            commands, claimed = self.started(G1_CONTROLLER='official', G1_END_EFFECTOR='inspire_dfq',
                                             G1_WORKSPACE_ROOT=folder, G1_ARM_IK_SOCKET='/tmp/test-g1-ik.sock')
            worker = next(command for command in commands if command['cmd'][0] == str(python))
            arm = next(command for command in commands if command['cmd'][0].endswith('/g1_arm_sdk_node'))
            self.assertEqual(worker['cmd'], [str(python), '-m', 'agent_harness.official_arm_ik_worker',
                                             '--socket', '/tmp/test-g1-ik.sock'])
            self.assertTrue(worker['respawn'])
            self.assertNotIn('--ik-socket', arm['cmd'])
            self.assertEqual(arm['cmd'][arm['cmd'].index('--gravity-urdf') + 1],
                             str(base / 'models' / self.bridge.DFQ_URDF))

    def test_operator_can_start_official_navigation_without_arm_control(self):

        commands, claimed = self.started(G1_CONTROLLER='official', G1_ARM_OUTLET='false')
        self.assertEqual([Path(item['cmd'][0]).name for item in commands], ['navigation_bridge_sdk_node'])

    def test_tracker_limits_follow_the_selected_controller(self):
        def files(nodes):
            return [Path(item).name for item in nodes['forward_path_tracking'].parameters if isinstance(item, str)]
        with patch.dict(os.environ, {}):
            os.environ.pop('G1_CONTROLLER', None)
            self.assertEqual(files(self.nodes(True)), ['gcopter_param.yaml', 'g1_mpc.yaml', 'mpc_param.yaml',
                                                       'navigation_bridge.yaml', 'forward_tracking.yaml'])
        with patch.dict(os.environ, {'G1_CONTROLLER': 'official'}):
            self.assertEqual(files(self.nodes(True)), [
                'gcopter_param.yaml', 'g1_mpc.yaml', 'mpc_param.yaml', 'navigation_bridge_official.yaml',
                'forward_tracking.yaml', 'forward_tracking_official.yaml'])
        with patch.dict(os.environ, {'G1_CONTROLLER': 'vendor'}), self.assertRaises(ValueError):
            self.nodes(True)

    def test_official_tracker_requests_stay_inside_the_official_speed_scale(self):
        import yaml
        root = Path(__file__).resolve().parents[1] / 'src/g1_navigation'
        forward = {}
        for name in ('forward_tracking.yaml', 'forward_tracking_official.yaml'):
            with (root / 'mpc_tracking/config' / name).open(encoding='utf-8') as stream:
                forward.update(yaml.safe_load(stream)['/**']['ros__parameters']['forward'])
        encoder = self.bridge_values('navigation_bridge_official.yaml')['encoder']
        self.assertLessEqual(forward['cruise_speed_m_s'], encoder['forward_speed_mps'])
        self.assertLessEqual(forward['turn_speed_m_s'], forward['cruise_speed_m_s'])
        self.assertLessEqual(forward['max_yaw_command_rad_s'], encoder['yaw_speed_rad_s'])
        self.assertLessEqual(forward['min_rotation_command_rad_s'], forward['max_yaw_command_rad_s'])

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
