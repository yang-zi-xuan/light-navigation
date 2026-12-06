"""Fake process/service inventories only: no signals, ROS, USB or systemd access."""
from dataclasses import replace
import importlib.util
from pathlib import Path
import signal
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch


spec = importlib.util.spec_from_file_location('collection_process_guard',
    Path(__file__).resolve().parents[1] / 'scripts/collection_process_guard.py')
guard = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = guard
spec.loader.exec_module(guard)
UID = 1000


def process(pid, argv, ppid=1, uid=UID, domain='0', state='S', start=None, service=None):
    return guard.Process(pid, ppid, pid * 100 if start is None else start,
                         uid, tuple(argv), state, domain, service)


def launch(pid=10, **kwargs):
    return process(pid, ['python3', '/opt/ros/foxy/bin/ros2', 'launch',
                         'sensor_hub', 'sensor_hub.launch.py'], **kwargs)


def node(pid=11, name='phone_camera_node', **kwargs):
    return process(pid, ['python3', '/other/install/sensor_hub/lib/sensor_hub/' + name], **kwargs)


def fusion(pid=30, root='/fusion', domain='0'):
    return process(pid, ['/usr/bin/python3', root + '/scripts/g1_process_lifecycle.py',
                         '--run-owned', root, '--', 'ros2', 'launch',
                         'g1_navigation_bringup', 'fusion.launch.py',
                         'pocket4_config:=/profiles/p4.yaml'], domain=domain)


def camera_driver(pid, kind='scrcpy', **kwargs):
    fifo = '/tmp/scrcpy-camera-test123/camera.mkv'
    argv = {
        'scrcpy': [str(guard.REPO_ROOT / 'phone_camera/bin/scrcpy'),
                   '-s', 'test-phone', '--video-source=camera', '--record=' + fifo],
        'gst': ['gst-launch-1.0', '-q', 'filesrc', 'location=' + fifo,
                '!', 'matroskademux', '!', 'fdsink', 'fd=1'],
        'adb': ['adb', '-s', 'test-phone', 'shell',
                'CLASSPATH=/data/local/tmp/scrcpy-server.jar', 'app_process', '/',
                'com.genymobile.scrcpy.Server', '3.3.4', 'video_source=camera'],
    }[kind]
    return replace(process(pid, argv, **kwargs), phone_capture_root=str(guard.REPO_ROOT))


class SelectionTests(unittest.TestCase):
    def test_standalone_pocket_is_not_a_phone_replacement_target(self):
        pocket = node(300, "pocket3_node", service="astra-pocket.service")
        self.assertNotIn(pocket.pid, self.selected(pocket))
        with patch.object(guard, "configured_pockets", return_value={"pocket3"}), self.assertRaises(RuntimeError):
            guard.check_collection_start({pocket.pid: pocket}, '0', 'combined-profile.yaml')

    def test_standalone_pocket_can_start_alongside_split_phone(self):
        owner = launch()
        owner = replace(owner, argv=(*owner.argv, 'external_pockets:=true', 'config:=/combined.yaml'))
        with patch.object(guard, "configured_pockets", side_effect=AssertionError("external camera re-opened")):
            guard.check_fusion_start({owner.pid: owner}, '0', None, {'pocket3'})

    def selected(self, *items, domain='0', protected=()):
        return guard.select_targets({item.pid: item for item in items}, UID, set(protected), domain)

    def test_matches_launch_and_installed_or_module_nodes(self):
        items = [launch(), node(), process(12, ['python3', '-m', 'sensor_hub.phone_gps_node'])]
        self.assertEqual(set(self.selected(*items)), {10, 11, 12})

    def test_matching_names_in_other_programs_are_not_targets(self):
        for argv in (['grep', 'phone_camera_node'], ['bash', '-c', 'ros2 launch sensor_hub sensor_hub.launch.py'],
                     ['python3', '-c', 'sensor_hub.phone_camera_node'], ['/unrelated/phone_camera_node'],
                     ['python3', '/other/install/sensor_hub/lib/sensor_hub/record_phone_image'],
                     ['ros2', 'launch', 'other', 'sensor_hub.launch.py']):
            with self.subTest(argv=argv):
                self.assertFalse(self.selected(process(10, argv)))

    def test_waiting_startup_shells_are_not_terminated(self):
        for name in ('run_phone_sensors.sh', 'run_g1_15_sensors.sh', 'start_sensor_hub.sh'):
            with self.subTest(name=name):
                self.assertFalse(self.selected(process(10, ['bash', '/other/' + name])))

    def test_only_phone_subprocesses_and_explicit_nodes_are_selected(self):
        items = [launch(), node(ppid=10), node(12, 'realsense_node', ppid=10),
                 process(13, ['/other/phone_camera/bin/scrcpy', '--video-source=camera'], ppid=11),
                 process(14, ['gst-launch-1.0', '-q', 'filesrc'], ppid=11),
                 process(15, ['adb', '-s', 'phone', 'shell', 'scrcpy'], ppid=13),
                 process(16, ['adb', '-L', 'tcp:5037', 'fork-server', 'server'], ppid=13),
                 process(17, ['python3', '/other/stream_depth_history.py'], ppid=10),
                 process(18, ['/other/g1_four_policies'], ppid=1),
                 process(19, ['python3', '-m', 'agent_harness.ros_sensor_bridge'], ppid=1)]
        self.assertEqual(set(self.selected(*items)), {10, 11, 12, 13, 14, 15})

    def test_orphaned_capture_drivers_are_selected_without_the_old_node(self):
        items = [camera_driver(20, 'scrcpy'), camera_driver(21, 'gst'), camera_driver(22, 'adb')]
        self.assertEqual(set(self.selected(*items)), {20, 21, 22})
        self.assertTrue(all(guard.classify(item) == 'phone_driver' for item in items))

    def test_capture_source_requires_both_current_checkout_markers(self):
        root = str(guard.REPO_ROOT).encode()
        server = str(guard.REPO_ROOT / 'phone_camera/bin/scrcpy-server').encode()
        valid = {b'SENSOR_HUB_REPO_ROOT': root, b'SCRCPY_SERVER_PATH': server}
        self.assertEqual(guard.phone_capture_source(valid), str(guard.REPO_ROOT))
        for environment in ({}, {b'SENSOR_HUB_REPO_ROOT': root}, {b'SCRCPY_SERVER_PATH': server},
                            {**valid, b'SENSOR_HUB_REPO_ROOT': b'/other-checkout'},
                            {**valid, b'SCRCPY_SERVER_PATH': b'/other-checkout/phone_camera/bin/scrcpy-server'},
                            {**valid, b'SCRCPY_SERVER_PATH': b'phone_camera/bin/scrcpy-server'}):
            with self.subTest(environment=environment):
                self.assertEqual(guard.phone_capture_source(environment), '')

    def test_unmarked_and_external_capture_drivers_are_preserved(self):
        for kind in ('scrcpy', 'gst', 'adb'):
            for root in ('', '/other-checkout'):
                with self.subTest(kind=kind, root=root):
                    self.assertFalse(self.selected(replace(camera_driver(20, kind), phone_capture_root=root)))

    def test_driver_markers_do_not_match_unrelated_commands(self):
        scrcpy = str(guard.REPO_ROOT / 'phone_camera/bin/scrcpy')
        fifo = '/tmp/scrcpy-camera-test123/camera.mkv'
        cases = (
            ['/other-checkout/phone_camera/bin/scrcpy', '--video-source=camera', '--record=' + fifo],
            [scrcpy, '--video-source=display', '--record=' + fifo],
            [scrcpy, '--video-source=camera', '--record=/tmp/recording.mkv'],
            [scrcpy, '--video-source=camera', '--record=scrcpy-camera-test123/camera.mkv'],
            ['gst-launch-1.0', 'filesrc', 'location=/tmp/movie.mkv', '!', 'fdsink', 'fd=1'],
            ['gst-launch-1.0', 'filesrc', 'location=' + fifo, '!', 'autovideosink'],
            ['gst-launch-1.0', 'filesrc', 'location=' + fifo, '!', 'fdsink', 'fd=2'],
            ['adb', '-L', 'tcp:5037', 'fork-server', 'server'],
            ['adb', 'shell', 'echo', 'com.genymobile.scrcpy.Server', 'video_source=camera'],
            ['adb', 'shell', 'CLASSPATH=/data/local/tmp/scrcpy-server.jar', 'app_process', '/',
             'com.genymobile.scrcpy.Server', '3.3.4', 'video_source=display'],
            ['adb', 'shell', 'CLASSPATH=/other.jar', 'app_process', '/',
             'com.genymobile.scrcpy.Server', '3.3.4', 'video_source=camera'],
        )
        for argv in cases:
            with self.subTest(argv=argv):
                item = replace(process(20, argv), phone_capture_root=str(guard.REPO_ROOT))
                self.assertFalse(self.selected(item))

    def test_orphaned_drivers_keep_domain_uid_service_and_ancestor_protections(self):
        for kind in ('scrcpy', 'gst', 'adb'):
            with self.subTest(kind=kind):
                self.assertFalse(self.selected(camera_driver(20, kind, domain='185')))
                self.assertFalse(self.selected(camera_driver(20, kind), protected={20}))
                self.assertFalse(self.selected(camera_driver(20, kind, state='Z')))
                for kwargs in ({'domain': None}, {'uid': UID + 1}, {'service': 'custom-collector.service'}):
                    with self.subTest(kwargs=kwargs), self.assertRaises(RuntimeError):
                        self.selected(camera_driver(20, kind, **kwargs))

    def test_other_domains_protected_ancestors_and_dead_nodes_survive(self):
        self.assertEqual(set(self.selected(launch(), node(domain='185'), node(12, state='Z'),
                                          node(13), protected={10})), {13})

    def test_child_domain_controls_launch_domain(self):
        self.assertFalse(self.selected(launch(domain='0'), node(ppid=10, domain='185')))
        self.assertEqual(set(self.selected(launch(domain='0'), node(ppid=10, domain='185'), domain='185')), {10, 11})

    def test_mixed_domain_launch_is_not_stopped(self):
        with self.assertRaises(RuntimeError):
            self.selected(launch(), node(ppid=10), node(12, ppid=10, domain='185'))

    def test_foreign_user_or_unreadable_domain_blocks(self):
        for item in (node(uid=UID + 1), node(domain=None)):
            with self.subTest(item=item), self.assertRaises(RuntimeError):
                self.selected(item)
        self.assertFalse(self.selected(node(uid=UID + 1, domain='185')))

    def test_unknown_user_service_blocks_but_known_collectors_are_selected(self):
        with self.assertRaisesRegex(RuntimeError, 'custom-collector.service'):
            self.selected(node(service='custom-collector.service'))
        self.assertEqual(set(self.selected(node(service='astra-sensors.service'))), {11})
        self.assertFalse(self.selected(node(domain='185', service='custom-collector.service')))

    def test_cgroup_does_not_mistake_ssh_or_user_manager_for_a_collection_service(self):
        self.assertIsNone(guard.user_service_from_cgroup('0::/system.slice/sshd.service'))
        self.assertIsNone(guard.user_service_from_cgroup('0::/user.slice/user-1000.slice/session-1.scope'))
        self.assertIsNone(guard.user_service_from_cgroup('0::/user.slice/user-1000.slice/user@1000.service/app.slice/vscode.scope'))
        self.assertEqual(guard.user_service_from_cgroup(
            '0::/user.slice/user-1000.slice/user@1000.service/app.slice/custom-collector.service'),
            'custom-collector.service')

    def test_canonical_domains_and_invalid_domains(self):
        self.assertEqual(guard.normalized_domain('007'), '7')
        for value in ('-1', '233', 'nonsense', '', '0000'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                guard.normalized_domain(value)

    def test_replacing_phone_leaves_fusion_camera_alive(self):
        owned = replace(node(12, 'pocket4_node'), fusion_pocket_root='/fusion')
        self.assertEqual(set(self.selected(launch(), node(ppid=10), owned)), {10, 11})

    def test_camera_reservations_survive_without_running_camera_nodes(self):
        with patch.object(guard, 'configured_pockets', return_value={'pocket4'}):
            with self.assertRaisesRegex(RuntimeError, 'pocket4'):
                guard.check_collection_start({30: fusion()}, '0', '/selection.yaml')
            guard.check_collection_start({30: fusion(domain='185')}, '0', '/selection.yaml')
        with patch.object(guard, 'configured_pockets', return_value=set()):
            guard.check_collection_start({30: fusion()}, '0', '/phone-only.yaml')

    def test_fusion_start_will_not_take_over_other_camera_collector(self):
        own_camera = replace(node(12, 'pocket4_node'), fusion_pocket_root='/fusion')
        guard.check_fusion_start({30: fusion(), 12: own_camera}, '0', '/fusion', {'pocket4'})
        with self.assertRaisesRegex(RuntimeError, '其他融合实例'):
            guard.check_fusion_start({30: fusion(root='/other')}, '0', '/fusion', {'pocket4'})
        with self.assertRaisesRegex(RuntimeError, '已有采集进程'):
            guard.check_fusion_start({12: node(12, 'pocket4_node')}, '0', '/fusion', {'pocket4'})

    def test_fusion_start_sees_legacy_selection_before_camera_exists(self):
        collector = process(14, ['/usr/bin/python3', '/opt/ros/foxy/bin/ros2', 'launch',
                                 'sensor_hub', 'sensor_hub.launch.py', 'config:=/camera.yaml'])
        with patch.object(guard, 'configured_pockets', return_value={'pocket3'}) as parse:
            guard.check_fusion_start({14: collector}, '0', '/fusion', {'pocket4'})
            parse.assert_called_once_with(Path('/camera.yaml'))
            with self.assertRaisesRegex(RuntimeError, '同款 Pocket'):
                guard.check_fusion_start({14: collector}, '0', '/fusion', {'pocket3'})


class World:
    def __init__(self, *items):
        self.items = {item.pid: item for item in items}
        self.now, self.signals = 0., []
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

    def stop(self, **kwargs):
        guard.stop_conflicts(self.scan, self.send, lambda: self.now, self.sleep,
                             UID, set(), '0', grace=(.2, .2, .2), announce=lambda *_: None, **kwargs)


class ShutdownTests(unittest.TestCase):
    def test_orphaned_capture_drivers_exit_before_shutdown_completes(self):
        world = World(*(camera_driver(pid, kind) for pid, kind in
                        ((20, 'scrcpy'), (21, 'gst'), (22, 'adb'))))
        world.after_send = lambda item, number: world.items.pop(item.pid, None) if number == signal.SIGTERM else None
        world.stop()
        self.assertFalse(world.items)
        self.assertEqual(world.signals,
                         [(pid, pid * 100, number) for number in (signal.SIGINT, signal.SIGTERM)
                          for pid in (20, 21, 22)])
        self.assertGreaterEqual(world.now, .4)  # Includes the quiet interval after the drivers exit.

    def test_orphaned_capture_driver_reused_pid_is_not_stopped(self):
        old = camera_driver(20)
        world = World(process(20, ['/unrelated/process'], start=999))
        world.stop(initial_targets=[old])
        self.assertFalse(world.signals)

    def test_launch_gets_first_interrupt_and_shared_camera_survives(self):
        camera = process(13, ['python3', '/other/stream_depth_history.py'], ppid=10)
        world = World(launch(), node(ppid=10), camera)
        def stop_tree(item, number):
            if item.pid == 10:
                world.items = {13: camera}
        world.after_send = stop_tree
        world.stop()
        self.assertEqual(world.signals, [(10, 1000, signal.SIGINT)])
        self.assertEqual(world.items, {13: camera})

    def test_orphaned_phone_driver_remains_tracked(self):
        child = process(12, ['scrcpy', '--video-source=camera'], ppid=11)
        world = World(node(), child)
        def orphan(item, number):
            world.items.pop(item.pid, None)
            if item.pid == 11:
                world.items[12] = replace(child, ppid=1)
        world.after_send = orphan
        world.stop()
        self.assertEqual({pid for pid, _, _ in world.signals}, {11, 12})

    def test_initial_phone_driver_remains_tracked_after_systemd_parent_exit(self):
        old = process(12, ['scrcpy', '--video-source=camera'], ppid=11)
        world = World(replace(old, ppid=1))
        world.after_send = lambda item, _: world.items.pop(item.pid, None)
        world.stop(initial_targets=[old])
        self.assertEqual(world.signals[0][0], 12)

    def test_reused_pid_is_not_stopped(self):
        old = process(12, ['scrcpy'], ppid=11)
        replacement = process(12, ['/unrelated/process'], start=999)
        world = World(replacement)
        world.stop(initial_targets=[old])
        self.assertFalse(world.signals)

    def test_escalates_and_checks_quiet_interval(self):
        world = World(node())
        spawned = []
        world.after_send = lambda item, number: world.items.pop(item.pid, None) if number == signal.SIGTERM else None
        def once():
            if not world.items and not spawned:
                world.items[12] = node(12)
                spawned.append(True)
        world.after_sleep = once
        world.stop()
        self.assertEqual({pid for pid, _, _ in world.signals}, {11, 12})
        self.assertIn(signal.SIGTERM, [number for _, _, number in world.signals])

    def test_unresponsive_collector_fails_start(self):
        world = World(node())
        with self.assertRaises(RuntimeError):
            world.stop()
        self.assertEqual([number for _, _, number in world.signals],
                         [signal.SIGINT, signal.SIGTERM, signal.SIGKILL])

    def test_stopped_collector_is_resumed_to_handle_interrupt(self):
        world = World(node(state='T'))
        world.after_send = lambda item, number: world.items.pop(item.pid, None) if number == signal.SIGCONT else None
        world.stop()
        self.assertEqual([number for _, _, number in world.signals], [signal.SIGINT, signal.SIGCONT])

    def test_send_verifies_pid_start_time_and_uid(self):
        old = node()
        for current in (None, replace(old, start_time=99), replace(old, uid=UID + 1)):
            with self.subTest(current=current), patch.object(guard, 'read_process', return_value=current), \
                    patch.object(guard.os, 'kill') as kill:
                guard.send_signal(old, signal.SIGINT)
                kill.assert_not_called()


def properties(entry='run_g1_15_sensors.sh', **updates):
    result = {'LoadState': 'loaded', 'ActiveState': 'active', 'MainPID': '10',
              'ExecStart': '{ path=/bin/bash ; argv[]=/bin/bash /other/' + entry + ' ; ignore_errors=no ; }',
              'Environment': 'ROS_DOMAIN_ID=0', 'KillMode': 'process'}
    result.update(updates)
    return result


class ServiceTests(unittest.TestCase):
    def test_known_collection_service_including_restart_backoff(self):
        for info in (properties(), properties(MainPID='0', ActiveState='activating')):
            self.assertTrue(guard.validate_service('astra-sensors.service', info, {}, set(), '0'))

    def test_foreign_domain_and_current_launcher_service_are_preserved(self):
        self.assertFalse(guard.validate_service('astra-sensors.service', properties(),
                                               {10: launch(domain='185')}, set(), '0'))
        self.assertFalse(guard.validate_service('astra-sensors.service', properties(), {}, {10}, '0'))

    def test_unknown_exec_or_shared_camera_group_kill_blocks(self):
        for info in (properties(entry='unrelated.sh'), properties(KillMode='control-group'),
                     properties(ExecStart='{ argv[]=/bin/bash -c run_phone_sensors.sh ; }')):
            with self.subTest(info=info), self.assertRaises(RuntimeError):
                guard.validate_service('astra-sensors.service', info, {}, set(), '0')
        self.assertTrue(guard.validate_service('astra-phone-sensors.service',
                        properties(entry='run_phone_sensors.sh', KillMode='control-group'), {}, set(), '0'))

    def test_checks_all_services_before_stopping_any(self):
        def props(name):
            return properties() if name == guard.SERVICES[0] else properties(entry='unrelated.sh')
        with patch.object(guard, 'service_properties', side_effect=props), \
                patch.object(guard.subprocess, 'run') as run:
            with self.assertRaises(RuntimeError):
                guard.stop_services({}, set(), '0')
            run.assert_not_called()

    def test_only_known_services_are_stopped_and_inactive_is_verified(self):
        stopped = []
        def props(name):
            return properties(ActiveState='inactive' if name in stopped else 'active')
        def run(argv, **kwargs):
            self.assertEqual(argv[:4], ['systemctl', '--user', '--no-ask-password', 'stop'])
            self.assertIn(argv[4], guard.SERVICES)
            stopped.append(argv[4])
            return SimpleNamespace(returncode=0)
        with patch.object(guard, 'service_properties', side_effect=props), \
                patch.object(guard, 'scan_processes', return_value={}), \
                patch.object(guard.subprocess, 'run', side_effect=run):
            guard.stop_services({}, set(), '0')
        self.assertEqual(stopped, list(guard.SERVICES))


if __name__ == '__main__':
    unittest.main()
