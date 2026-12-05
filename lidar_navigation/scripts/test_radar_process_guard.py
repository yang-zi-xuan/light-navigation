"""Read-only conflict detection for localization and navigation."""
from dataclasses import replace
import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('radar_process_guard', Path(__file__).with_name('radar_process_guard.py'))
guard = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = guard
spec.loader.exec_module(guard)

UID = 1000


def process(pid, argv, ppid=1, start=None, uid=UID, domain='0', state='S', service=None):
    return guard.Process(pid, ppid, start if start is not None else pid*100, uid,
                         tuple(argv), state, domain, service)


def lidar(pid=10, **kwargs):
    return process(pid, ['/other/install/point_lio_enhance/lib/point_lio_enhance/point_lio_enhance_node'], **kwargs)


def launch(pid=20, **kwargs):
    return process(pid, ['python3', '/opt/ros/foxy/bin/ros2', 'launch',
                         'g1_navigation_bringup', 'localization.launch.py'], **kwargs)


def wrapper(pid=30, **kwargs):
    return process(pid, ['bash', '/other/scripts/run_g1_debug.sh', 'all'], **kwargs)


class SelectionTests(unittest.TestCase):
    def selected(self, *items, protected=(), domain='0'):
        return guard.select_targets({p.pid:p for p in items}, UID, set(protected), domain)

    def test_exact_known_nodes_and_interpreted_manager(self):
        for name in ('point_lio_enhance_node', 'global_planning', 'forward_path_tracking',
                     'navigation_bridge_sdk_node', 'relative_goal_bridge', 'mpc_tracking', 'waypoint_queue'):
            with self.subTest(name=name):
                self.assertEqual(guard.classify(process(1, ['/other/install/'+name])), 'radar_node')
        self.assertEqual(guard.classify(process(2, ['python3', '/other/install/navigation_manager'])), 'radar_node')

    def test_external_split_runtimes_are_conflicts(self):
        bridge = process(10, ['/robot/lib/navigation_bridge/navigation_bridge_node'])
        hardware = replace(bridge, split_role='motion')
        existing_radar = replace(lidar(12), split_role='radar')
        with self.assertRaisesRegex(RuntimeError, '独立雷达导航'):
            guard.select_targets({12: existing_radar}, UID, set())
        with self.assertRaisesRegex(RuntimeError, '独立SONIC'):
            guard.select_targets({10: hardware}, UID, set())

    def test_radar_names_inside_other_arguments_are_not_executables(self):
        for argv in (['grep', 'point_lio_enhance_node'],
                     ['python3', '-c', 'point_lio_enhance_node'],
                     ['bash', '-c', 'ros2 launch g1_navigation_bringup navigation.launch.py'],
                     ['/robot/camera', '/logs/navigation_manager']):
            with self.subTest(argv=argv):
                self.assertIsNone(guard.classify(process(1, argv)))

    def test_starting_contender_without_navigation_children_is_not_selected(self):
        contender = process(31, ['bash', '/work/scripts/fusion_control.sh', 'start'])
        self.assertEqual(self.selected(contender), {})
        active = lidar(32, ppid=31)
        self.assertEqual(set(self.selected(contender, active)), {31, 32})

    def test_raw_lidar_driver_is_not_navigation(self):
        raw = process(30, ['/work/install/livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node'])
        self.assertEqual(self.selected(raw), {})

    def test_only_radar_component_container_is_selected(self):
        generic = process(1, ['/opt/ros/foxy/lib/rclcpp_components/component_container_mt'])
        camera = replace(generic, pid=2, argv=generic.argv+('--ros-args', '-r', '__node:=camera_components'))
        radar = replace(generic, pid=3, argv=generic.argv+('--ros-args', '-r', '__node:=g1_map_components'))
        self.assertEqual(set(self.selected(generic, camera, radar)), {3})

    def test_known_launch_and_non_radar_launch(self):
        direct = process(10, ['ros2', 'launch', 'g1_navigation_bringup', 'fusion.launch.py'])
        unrelated = process(30, ['ros2', 'launch', 'realsense2_camera', 'rs_launch.py'])
        self.assertEqual(set(self.selected(direct, launch(), unrelated)), {10, 20})

    def test_wrapper_modes_preserve_web_and_non_start_actions(self):
        for mode in ('all', 'passive', 'service', 'localization', 'navigation', 'bridge'):
            with self.subTest(mode=mode):
                self.assertEqual(guard.classify(process(1, ['bash', '/other/scripts/run_g1_debug.sh', mode])), 'radar_wrapper')
        for argv in (['bash', '/other/scripts/run_g1_debug.sh', 'web'],
                     ['bash', '/longan/lidar_navigation/scripts/fusion_control.sh', 'status'],
                     ['bash', '/longan/lidar_navigation/scripts/fusion_control.sh', 'build']):
            self.assertIsNone(guard.classify(process(1, argv)))
        self.assertEqual(guard.classify(process(1, ['python3', '/other/scripts/g1_stack_supervisor.py'])), 'radar_supervisor')
        self.assertEqual(guard.classify(process(1, ['python3', '/work/scripts/g1_process_lifecycle.py',
                                                   '--run-owned', '/work', '--', 'ros2'])), 'radar_supervisor')
        self.assertIsNone(guard.classify(process(1, ['python3', '/work/scripts/g1_process_lifecycle.py',
                                                    '--shutdown-owned', '/work'])))

    def test_reports_only_navigation_processes_and_their_children(self):
        owner = launch(10)
        radar = lidar(11, ppid=10)
        helper = process(12, ['/usr/bin/helper'], ppid=11)
        camera = process(13, ['/robot/camera_node'])
        motion = process(14, ['/robot/hiking_deploy_g1/run_d435_cpp'])
        astra = process(15, ['python3', '-m', 'agent_harness.trace_recorder'])
        shell = process(16, ['bash'])
        self.assertEqual(set(self.selected(owner, radar, helper, camera, motion, astra, shell)), {10, 11, 12})

    def test_protected_ancestors_and_other_domains_survive(self):
        root = wrapper(10)
        child = lidar(11, ppid=10)
        isolated = lidar(12, domain='185')
        dead = lidar(13, state='Z')
        self.assertEqual(set(self.selected(root, child, isolated, dead, protected={10})), {11})

    def test_wrapper_initial_domain_does_not_override_real_child_domain(self):
        root = wrapper(10, domain='0')
        child = lidar(11, ppid=10, domain='185')
        self.assertEqual(self.selected(root, child, domain='0'), {})
        self.assertEqual(set(self.selected(root, child, domain='185')), {10, 11})

    def test_wrapper_promoted_for_requested_child_domain(self):
        root = wrapper(10, domain='0')
        child = lidar(11, ppid=10, domain='7')
        self.assertEqual(set(self.selected(root, child, domain='7')), {10, 11})

    def test_mixed_domain_wrapper_is_reported_as_an_error(self):
        with self.assertRaises(RuntimeError):
            self.selected(wrapper(10), lidar(11, ppid=10), lidar(12, ppid=10, domain='185'))

    def test_foreign_user_in_the_same_domain_is_reported_as_an_error(self):
        with self.assertRaises(PermissionError):
            self.selected(lidar(uid=UID+1))
        self.assertEqual(self.selected(lidar(uid=UID+1, domain='185')), {})

    def test_unreadable_domain_does_not_hide_known_foreign_radar(self):
        with self.assertRaises(PermissionError):
            self.selected(lidar(uid=UID+1, domain=None))


class ServiceTests(unittest.TestCase):
    def setUp(self):
        self.uid = patch.object(guard.os, 'getuid', return_value=UID, create=True)
        self.account = patch.object(guard, 'account_name', return_value='unitree')
        self.uid.start()
        self.account.start()
        user_service = patch.object(guard, 'user_service_properties', return_value={'LoadState':'not-found'})
        user_service.start()
        self.addCleanup(user_service.stop)
        fusion_service = patch.object(guard, 'fusion_service_properties', return_value={'LoadState':'not-found'})
        fusion_service.start()
        self.addCleanup(fusion_service.stop)
        self.addCleanup(self.uid.stop)
        self.addCleanup(self.account.stop)

    def service(self, **changes):
        result = dict(LoadState='loaded', ActiveState='activating', SubState='auto-restart',
            User='unitree', Environment='ROS_DOMAIN_ID=0', MainPID='0',
            ExecStart='{ path=/bin/bash ; argv[]=/bin/bash /other/scripts/run_g1_debug.sh service ; }')
        result.update(changes)
        return result

    def test_new_observation_service_does_not_conflict_with_itself(self):
        props = self.service(User='', MainPID='50', ExecStart='/work/scripts/start_g1_15_observe.sh')
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'user_service_properties', return_value=props), \
                patch.object(guard.subprocess, 'run') as run:
            self.assertEqual(guard.plan_managed_services({}, protected={50}), [])
        run.assert_not_called()

    def fusion_service(self, **changes):
        return self.service(User='', ExecStart=(
            '{ path=/bin/bash ; argv[]=/bin/bash '+str(guard.FUSION_ENTRY)+
            ' start --actuate --controller official --end-effector inspire_dfq --pocket4 ; }'),
            **changes)

    def test_fusion_plan_is_read_only(self):
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', return_value=self.fusion_service()), \
                patch.object(guard.subprocess, 'run') as run:
            plans = guard.plan_managed_services({})
        self.assertEqual(len(plans), 1)
        self.assertEqual(plans[0][:2], (guard.USER_FUSION_SERVICE, True))
        run.assert_not_called()

    def test_fusion_service_cannot_match_foreign_or_nonlaunch_entry(self):
        entry = str(guard.FUSION_ENTRY)
        commands = ('/bin/bash /other/scripts/fusion_control.sh start',
                    '/bin/echo '+entry+' start', '/bin/bash -c "'+entry+' start"',
                    '/bin/bash '+entry+' shutdown', '/bin/bash '+entry+' status',
                    '/bin/bash '+entry, '/bin/bash '+entry+'.backup start')
        for command in commands:
            props = self.fusion_service()
            props['ExecStart'] = command
            with self.subTest(command=command), \
                    patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                    patch.object(guard, 'fusion_service_properties', return_value=props), \
                    patch.object(guard.subprocess, 'run') as run:
                with self.assertRaises(RuntimeError):
                    guard.plan_managed_services({})
                run.assert_not_called()

    def test_fusion_restart_entry_is_recognized(self):
        props = self.fusion_service()
        props['ExecStart'] = str(guard.FUSION_ENTRY)+' restart --actuate --controller official'
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', return_value=props), \
                patch.object(guard.subprocess, 'run') as run:
            plans = guard.plan_managed_services({})
        self.assertEqual(plans[0][0], guard.USER_FUSION_SERVICE)
        run.assert_not_called()

    def test_new_fusion_service_does_not_conflict_with_itself(self):
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', return_value=self.fusion_service(MainPID='50')), \
                patch.object(guard.subprocess, 'run') as run:
            self.assertEqual(guard.plan_managed_services({}, protected={50}), [])
        run.assert_not_called()

    def test_fusion_other_domain_is_preserved(self):
        props = self.fusion_service(Environment='ROS_DOMAIN_ID=185')
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', return_value=props), \
                patch.object(guard.subprocess, 'run') as run:
            self.assertEqual(guard.plan_managed_services({}, domain='0'), [])
        run.assert_not_called()

    def test_fusion_running_domain_overrides_unit_environment(self):
        item = lidar(domain='185', service=guard.USER_FUSION_SERVICE)
        props = self.fusion_service(MainPID=str(item.pid))
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', return_value=props), \
                patch.object(guard, 'read_process', return_value=item), \
                patch.object(guard.subprocess, 'run') as run:
            self.assertEqual(guard.plan_managed_services({}, domain='0'), [])
            with self.assertRaises(RuntimeError):
                guard.plan_managed_services({item.pid:item}, domain='0')
        run.assert_not_called()

    def test_fusion_foreign_owner_is_rejected(self):
        for owner, main_process in (('root', None), ('', lidar(uid=UID+1))):
            props = self.fusion_service(MainPID='10')
            props['User'] = owner
            with self.subTest(owner=owner), \
                    patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                    patch.object(guard, 'fusion_service_properties', return_value=props), \
                    patch.object(guard, 'read_process', return_value=main_process), \
                    patch.object(guard.subprocess, 'run') as run:
                with self.assertRaises(RuntimeError):
                    guard.plan_managed_services({})
                run.assert_not_called()

    def test_unrecognized_fusion_entry_invalidates_the_service_plan(self):
        props = self.fusion_service()
        props['ExecStart'] = '/bin/bash /other/scripts/fusion_control.sh start'
        with patch.object(guard, 'service_properties', return_value=self.service()), \
                patch.object(guard, 'fusion_service_properties', return_value=props), \
                patch.object(guard.subprocess, 'run') as run:
            with self.assertRaises(RuntimeError):
                self.assertEqual(guard.plan_managed_services({}), [])
        run.assert_not_called()

    def test_ssh_daemon_is_not_a_navigation_service(self):
        item = lidar(service='ssh.service')
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard.subprocess, 'run') as run:
            self.assertEqual(guard.plan_managed_services({item.pid:item}), [])
        run.assert_not_called()

    def test_delayed_auto_restart_without_pid_is_a_conflict(self):
        with patch.object(guard, 'service_properties', return_value=self.service()):
            plans = guard.plan_managed_services({})
        self.assertEqual(plans[0][0], guard.RADAR_SERVICE)

    def test_unknown_service_cannot_be_claimed_as_navigation(self):
        item = lidar(service='robot-all.service')
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard.subprocess, 'run') as run:
            with self.assertRaises(RuntimeError):
                self.assertEqual(guard.plan_managed_services({item.pid:item}), [])
        run.assert_not_called()

    def test_other_domain_service_is_preserved(self):
        with patch.object(guard, 'service_properties', return_value=self.service(Environment='G1_ROS_DOMAIN_ID=185')), \
                patch.object(guard.subprocess, 'run') as run:
            self.assertEqual(guard.plan_managed_services({}, domain='0'), [])
        run.assert_not_called()

    def test_service_running_domain_overrides_unit_environment(self):
        item = lidar(domain='185')
        with patch.object(guard, 'service_properties', return_value=self.service(MainPID=str(item.pid))), \
                patch.object(guard, 'read_process', return_value=item), patch.object(guard.subprocess, 'run') as run:
            self.assertEqual(guard.plan_managed_services({}, domain='0'), [])
        run.assert_not_called()

    def test_service_foreign_owner_or_replaced_exec_is_rejected(self):
        for item in (self.service(User='root'), self.service(ExecStart='/robot/camera-supervisor'),
                     self.service(ExecStart='/bin/echo /other/scripts/run_g1_debug.sh'),
                     self.service(ExecStart='/bin/bash -c /other/scripts/run_g1_debug.sh')):
            with self.subTest(item=item), patch.object(guard, 'service_properties', return_value=item), \
                    patch.object(guard.subprocess, 'run') as run:
                with self.assertRaises(RuntimeError):
                    guard.plan_managed_services({})
                run.assert_not_called()

    def test_inactive_service_is_not_a_conflict(self):
        with patch.object(guard, 'service_properties', return_value=self.service(ActiveState='inactive')), \
                patch.object(guard.subprocess, 'run') as run:
            self.assertEqual(guard.plan_managed_services({}), [])
        run.assert_not_called()


if __name__ == '__main__':
    unittest.main()
