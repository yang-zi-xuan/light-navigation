"""Radar exclusivity regressions; fake inventories never signal real processes.

The one Linux subprocess check scans only the two PIDs created by that test.
"""
from dataclasses import replace
import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('radar_process_guard', Path(__file__).with_name('radar_process_guard.py'))
guard = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = guard
spec.loader.exec_module(guard)

INT, TERM, KILL = signal.SIGINT, signal.SIGTERM, 9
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

    def test_standalone_radar_accepts_only_the_split_motion_bridge(self):
        bridge = process(10, ['/robot/lib/navigation_bridge/navigation_bridge_node'])
        hardware = replace(bridge, split_role='motion')
        existing_radar = replace(lidar(12), split_role='radar')
        self.assertEqual(guard.select_targets({10: hardware}, UID, set(), radar_only=True), {})
        self.assertEqual(guard.select_targets({10: bridge}, UID, set(), radar_only=True), {10: bridge})
        with self.assertRaisesRegex(RuntimeError, '独立雷达导航'):
            guard.select_targets({12: existing_radar}, UID, set(), radar_only=True)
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

    def test_stops_radar_tree_but_preserves_camera_motion_and_astra_siblings(self):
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

    def test_mixed_domain_wrapper_is_not_killed_wholesale(self):
        with self.assertRaises(RuntimeError):
            self.selected(wrapper(10), lidar(11, ppid=10), lidar(12, ppid=10, domain='185'))

    def test_foreign_user_same_domain_blocks_before_any_signals(self):
        with self.assertRaises(PermissionError):
            self.selected(lidar(uid=UID+1))
        self.assertEqual(self.selected(lidar(uid=UID+1, domain='185')), {})

    def test_unreadable_domain_does_not_hide_known_foreign_radar(self):
        with self.assertRaises(PermissionError):
            self.selected(lidar(uid=UID+1, domain=None))


class World:
    def __init__(self, *items):
        self.items = {p.pid:p for p in items}
        self.now = 0.
        self.signals = []
        self.after_send = lambda *_: None
        self.after_sleep = lambda: None

    def scan(self):
        return dict(self.items)

    def send(self, item, number):
        self.signals.append((item.pid, item.start_time, number))
        self.after_send(item, number)

    def sleep(self, seconds):
        self.now += seconds
        self.after_sleep()

    def stop(self):
        with patch.object(guard.signal, 'SIGKILL', KILL, create=True):
            guard.stop_conflicts(self.scan, self.send, lambda:self.now, self.sleep,
                                 UID, set(), grace=(.2, .2, .2), announce=lambda *_:None)


class ShutdownTests(unittest.TestCase):
    def test_stopped_owner_gets_interrupt_then_continue(self):
        world = World(lidar(state='T'))
        world.after_send = lambda item, number: world.items.pop(item.pid, None) if number == signal.SIGCONT else None
        world.stop()
        self.assertEqual([number for _, _, number in world.signals], [INT, signal.SIGCONT])

    def test_graceful_launch_receives_only_one_initial_interrupt(self):
        world = World(launch(10), lidar(11, ppid=10))
        def exit_tree(item, number):
            if item.pid == 10 and number == INT:
                world.items.clear()
        world.after_send = exit_tree
        world.stop()
        self.assertEqual(world.signals, [(10, 1000, INT)])

    def test_ignored_interrupt_escalates_to_term_without_kill(self):
        camera = process(15, ['/robot/camera_node'])
        world = World(lidar(), camera)
        world.after_send = lambda item, number: world.items.pop(item.pid, None) if number == TERM else None
        world.stop()
        self.assertEqual([number for _, _, number in world.signals], [INT, TERM])
        self.assertEqual(world.items, {camera.pid:camera})

    def test_orphaned_non_matching_descendant_is_still_cleaned(self):
        worker = process(11, ['/usr/bin/worker'], ppid=10)
        world = World(launch(10), worker)
        def exit_parent(item, number):
            if item.pid == 10:
                world.items.pop(10, None)
                world.items[11] = replace(worker, ppid=1)
            elif number == TERM:
                world.items.pop(11, None)
        world.after_send = exit_parent
        world.stop()
        self.assertIn((11, 1100, TERM), world.signals)
        self.assertFalse(world.items)

    def test_reused_pid_no_longer_matches_tracked_worker(self):
        worker = process(11, ['/usr/bin/worker'], ppid=10)
        replacement = process(11, ['/robot/camera_node'], start=9999)
        world = World(launch(10), worker)
        def recycle(item, number):
            if item.pid == 10:
                world.items.pop(10, None)
                world.items[11] = replacement
        world.after_send = recycle
        world.stop()
        self.assertEqual(world.signals, [(10, 1000, INT)])
        self.assertEqual(world.items[11], replacement)

    def test_respawn_during_quiet_period_is_not_missed(self):
        world = World(lidar(10))
        spawned = []
        world.after_send = lambda item, number: world.items.pop(item.pid, None)
        def respawn_once():
            if not spawned:
                world.items[12] = lidar(12)
                spawned.append(True)
        world.after_sleep = respawn_once
        world.stop()
        self.assertEqual({pid for pid, _, _ in world.signals}, {10, 12})

    def test_remaining_radar_aborts_start_after_all_escalations(self):
        world = World(lidar())
        with self.assertRaises(RuntimeError):
            world.stop()
        self.assertEqual([number for _, _, number in world.signals], [INT, TERM, KILL])

    def test_foreign_owner_aborts_before_send(self):
        world = World(lidar(uid=UID+1))
        with self.assertRaises(PermissionError):
            world.stop()
        self.assertFalse(world.signals)

    def test_signal_function_checks_pid_start_time_and_owner(self):
        original = lidar()
        for current in (replace(original, start_time=9999), replace(original, uid=UID+1), None):
            with self.subTest(current=current), patch.object(guard, 'read_process', return_value=current), \
                    patch.object(guard.os, 'kill') as kill:
                guard.send_signal(original, TERM)
                kill.assert_not_called()
        with patch.object(guard, 'read_process', return_value=original), patch.object(guard.os, 'kill') as kill:
            guard.send_signal(original, TERM)
            kill.assert_called_once_with(original.pid, TERM)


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

    def test_user_observation_service_is_stopped_before_process_cleanup(self):
        props = self.service(User='', ExecStart='{ path=/bin/bash ; argv[]=/bin/bash /work/scripts/start_g1_15_observe.sh ; }')
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'user_service_properties', side_effect=[props, dict(props, ActiveState='inactive')]), \
                patch.object(guard.subprocess, 'run', return_value=SimpleNamespace(returncode=0)) as run:
            guard.stop_managed_services({})
        self.assertEqual(run.call_args.args[0], ['systemctl', '--user', '--no-ask-password', 'stop', guard.USER_RADAR_SERVICE])

    def test_new_observation_service_does_not_stop_itself(self):
        props = self.service(User='', MainPID='50', ExecStart='/work/scripts/start_g1_15_observe.sh')
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'user_service_properties', return_value=props), \
                patch.object(guard.subprocess, 'run') as run:
            guard.stop_managed_services({}, protected={50})
        run.assert_not_called()

    def fusion_service(self, **changes):
        return self.service(User='', ExecStart=(
            '{ path=/bin/bash ; argv[]=/bin/bash '+str(guard.FUSION_ENTRY)+
            ' start --actuate --controller official --end-effector inspire_dfq --pocket4 ; }'),
            **changes)

    def test_workspace_fusion_service_is_stopped_and_confirmed(self):
        props = self.fusion_service()
        item = lidar(service=guard.USER_FUSION_SERVICE)
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', side_effect=[props, dict(props, ActiveState='inactive')]), \
                patch.object(guard.subprocess, 'run', return_value=SimpleNamespace(returncode=0)) as run:
            guard.stop_managed_services({item.pid:item})
        run.assert_called_once()
        self.assertEqual(run.call_args.args[0],
                         ['systemctl', '--user', '--no-ask-password', 'stop', guard.USER_FUSION_SERVICE])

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
                    guard.stop_managed_services({})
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

    def test_new_fusion_service_does_not_stop_itself(self):
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', return_value=self.fusion_service(MainPID='50')), \
                patch.object(guard.subprocess, 'run') as run:
            guard.stop_managed_services({}, protected={50})
        run.assert_not_called()

    def test_fusion_other_domain_is_preserved(self):
        props = self.fusion_service(Environment='ROS_DOMAIN_ID=185')
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', return_value=props), \
                patch.object(guard.subprocess, 'run') as run:
            guard.stop_managed_services({}, domain='0')
        run.assert_not_called()

    def test_fusion_running_domain_overrides_unit_environment(self):
        item = lidar(domain='185', service=guard.USER_FUSION_SERVICE)
        props = self.fusion_service(MainPID=str(item.pid))
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', return_value=props), \
                patch.object(guard, 'read_process', return_value=item), \
                patch.object(guard.subprocess, 'run') as run:
            guard.stop_managed_services({}, domain='0')
            with self.assertRaises(RuntimeError):
                guard.stop_managed_services({item.pid:item}, domain='0')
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
                    guard.stop_managed_services({})
                run.assert_not_called()

    def test_fusion_validation_precedes_stopping_any_service(self):
        props = self.fusion_service()
        props['ExecStart'] = '/bin/bash /other/scripts/fusion_control.sh start'
        with patch.object(guard, 'service_properties', return_value=self.service()), \
                patch.object(guard, 'fusion_service_properties', return_value=props), \
                patch.object(guard.subprocess, 'run') as run:
            with self.assertRaises(RuntimeError):
                guard.stop_managed_services({})
        run.assert_not_called()

    def test_fusion_service_must_reach_inactive(self):
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard, 'fusion_service_properties', return_value=self.fusion_service()), \
                patch.object(guard.subprocess, 'run', return_value=SimpleNamespace(returncode=0)):
            with self.assertRaises(RuntimeError):
                guard.stop_managed_services({})

    def test_ssh_daemon_is_not_stopped_with_foreground_navigation(self):
        item = lidar(service='ssh.service')
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard.subprocess, 'run') as run:
            guard.stop_managed_services({item.pid:item})
        run.assert_not_called()

    def test_delayed_auto_restart_without_pid_is_stopped(self):
        with patch.object(guard, 'service_properties', side_effect=[self.service(), self.service(ActiveState='inactive')]), \
                patch.object(guard.subprocess, 'run', return_value=SimpleNamespace(returncode=0)) as run:
            guard.stop_managed_services({})
        self.assertEqual(run.call_args.args[0], ['systemctl', '--no-ask-password', 'stop', guard.RADAR_SERVICE])

    def test_unavailable_permission_aborts_instead_of_killing_children(self):
        with patch.object(guard, 'service_properties', return_value=self.service()), \
                patch.object(guard.subprocess, 'run', return_value=SimpleNamespace(returncode=1)) as run, \
                patch.object(guard, 'send_signal') as send:
            with self.assertRaises(RuntimeError):
                guard.stop_managed_services({})
        self.assertEqual(run.call_count, 2)
        self.assertEqual(run.call_args_list[1].args[0][:2], ['sudo', '-n'])
        send.assert_not_called()

    def test_unexpected_mixed_service_is_not_stopped(self):
        item = lidar(service='robot-all.service')
        with patch.object(guard, 'service_properties', return_value={'LoadState':'not-found'}), \
                patch.object(guard.subprocess, 'run') as run:
            with self.assertRaises(RuntimeError):
                guard.stop_managed_services({item.pid:item})
        run.assert_not_called()

    def test_other_domain_service_is_preserved(self):
        with patch.object(guard, 'service_properties', return_value=self.service(Environment='G1_ROS_DOMAIN_ID=185')), \
                patch.object(guard.subprocess, 'run') as run:
            guard.stop_managed_services({}, domain='0')
        run.assert_not_called()

    def test_service_running_domain_overrides_unit_environment(self):
        item = lidar(domain='185')
        with patch.object(guard, 'service_properties', return_value=self.service(MainPID=str(item.pid))), \
                patch.object(guard, 'read_process', return_value=item), patch.object(guard.subprocess, 'run') as run:
            guard.stop_managed_services({}, domain='0')
        run.assert_not_called()

    def test_service_must_reach_inactive_before_new_launch(self):
        with patch.object(guard, 'service_properties', return_value=self.service()), \
                patch.object(guard.subprocess, 'run', return_value=SimpleNamespace(returncode=0)):
            with self.assertRaises(RuntimeError):
                guard.stop_managed_services({})

    def test_service_foreign_owner_or_replaced_exec_is_rejected(self):
        for item in (self.service(User='root'), self.service(ExecStart='/robot/camera-supervisor'),
                     self.service(ExecStart='/bin/echo /other/scripts/run_g1_debug.sh'),
                     self.service(ExecStart='/bin/bash -c /other/scripts/run_g1_debug.sh')):
            with self.subTest(item=item), patch.object(guard, 'service_properties', return_value=item), \
                    patch.object(guard.subprocess, 'run') as run:
                with self.assertRaises(RuntimeError):
                    guard.stop_managed_services({})
                run.assert_not_called()

    def test_inactive_service_does_not_need_stop(self):
        with patch.object(guard, 'service_properties', return_value=self.service(ActiveState='inactive')), \
                patch.object(guard.subprocess, 'run') as run:
            guard.stop_managed_services({})
        run.assert_not_called()


@unittest.skipUnless(sys.platform.startswith('linux'), 'Linux /proc and POSIX signals required')
class RealOwnedSubprocessTests(unittest.TestCase):
    def test_only_created_radar_is_terminated_camera_sibling_survives(self):
        children = []
        try:
            code = 'import signal,time; signal.signal(signal.SIGINT,signal.SIG_IGN); print("ready",flush=True); time.sleep(30)'
            for _ in range(2):
                child = subprocess.Popen([sys.executable, '-u', '-c', code], stdout=subprocess.PIPE, text=True)
                children.append(child)
                self.assertEqual(child.stdout.readline().strip(), 'ready')
            radar, camera = children
            def scan_owned_only():
                result = {}
                for child in children:
                    item = guard.read_process(child.pid)
                    if item:
                        argv = ('/fake/point_lio_enhance_node',) if child is radar else ('/fake/camera_node',)
                        result[item.pid] = replace(item, argv=argv, domain='0')
                return result
            guard.stop_conflicts(scan_owned_only, guard.send_signal, guard.time.monotonic, guard.time.sleep,
                                 os.getuid(), set(), grace=(.15, .5, .2), announce=lambda *_:None)
            self.assertEqual(radar.wait(timeout=2), -signal.SIGTERM)
            self.assertIsNone(camera.poll())
        finally:
            for child in children:
                if child.poll() is None:
                    child.kill()
                child.wait(timeout=2)
                if child.stdout:
                    child.stdout.close()


if __name__ == '__main__':
    unittest.main()
