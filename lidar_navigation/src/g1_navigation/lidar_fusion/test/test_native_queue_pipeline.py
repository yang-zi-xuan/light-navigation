"""Original Codex RPCs against a local queue, observer and fused map sources.

Only synthetic sensors in ROS domain 191 on loopback; no SDK or hardware node.
"""
import concurrent.futures
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

ENABLED = os.getenv('RUN_ROS_NATIVE_QUEUE_TESTS') == '1'
if ENABLED:
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from point_lio_enhance.msg import LioInfo
    from plan_interfaces.msg import MincoTrajectory, NavigationGoal, NavigationProgress
    sys.path.insert(0, str(Path(__file__).resolve().parents[5] / 'vln_demo'))
    from agent_harness.lidar_ros import LidarRosBridge


@unittest.skipUnless(ENABLED, 'requires explicit isolated ROS opt-in')
class NativeQueuePipeline(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.environ.get('ROS_DOMAIN_ID'), '191')
        self.assertEqual(os.environ.get('ROS_LOCALHOST_ONLY'), '1')
        self.assertIn('lo', os.environ.get('CYCLONEDDS_URI', ''))
        self.temp = tempfile.TemporaryDirectory(prefix='codex-native-queue-test-')
        self.processes, self.logs = [], []
        self.addCleanup(self.cleanup)
        rclpy.init()
        self.node = rclpy.create_node('codex_native_queue_fixture')
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=1)
        os.environ['LONGAN_NAVIGATION_ARCHIVE_DIR'] = self.temp.name
        self.bridge = LidarRosBridge(self.node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.goals, self.states = [], []
        self.node.create_subscription(NavigationGoal, '/g1/navigation/active_goal', self.goals.append, latched)
        self.node.create_subscription(String, '/g1/navigation/state',
                                      lambda m: self.states.append(json.loads(m.data)), 10)
        self.progress = self.node.create_publisher(NavigationProgress, '/g1/navigation/progress', 10)
        self.manual = self.node.create_publisher(String, '/g1/navigation/bridge_state', latched)
        self.controller = self.node.create_publisher(String, '/g1/controller/status', 10)
        self.odom = self.node.create_publisher(Odometry, '/Odometry_to_base_link', qos_profile_sensor_data)
        self.grid = self.node.create_publisher(OccupancyGrid, '/g1/navigation/local_grid', qos_profile_sensor_data)
        self.esdf = self.node.create_publisher(OccupancyGrid, '/esdf_map', latched)
        self.obstacles = self.node.create_publisher(PointCloud2, '/dynamic_obstacles', qos_profile_sensor_data)
        self.lio = self.node.create_publisher(LioInfo, '/point_lio_enhance/lio_info', qos_profile_sensor_data)
        self.node.create_service(Trigger, '/g1/navigation/bridge_resume', self.sdk_resume)
        self.node.create_timer(.1, self.sensors)
        self.start('navigation_bridge', 'waypoint_queue', '-p', 'codex_adapter:=true',
                   '-p', 'queue.preview_enabled:=false')
        self.start('lidar_fusion', 'navigation_manager')
        self.until(lambda: bool(self.states and self.states[-1].get('pose')), 20)

    def start(self, package, executable, *args):
        binary = Path(get_package_prefix(package)) / 'lib' / package / executable
        self.assertTrue(binary.is_file(), str(binary))
        log = open(Path(self.temp.name) / (executable + '.log'), 'w+')
        self.logs.append(log)
        self.processes.append(subprocess.Popen([str(binary), '--ros-args', *args],
                                               stdout=log, stderr=subprocess.STDOUT,
                                               cwd=self.temp.name))

    def sensors(self):
        stamp = self.node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.frame_id = 'map'; odom.child_frame_id = 'g1_base_link'
        odom.header.stamp = stamp; odom.pose.pose.orientation.w = 1.0
        self.odom.publish(odom)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'; grid.header.stamp = stamp
        grid.info.width = grid.info.height = 20; grid.info.resolution = 1.0
        grid.info.origin.position.x = grid.info.origin.position.y = -10.0
        grid.info.origin.orientation.w = 1.0; grid.data = [0] * 400
        self.grid.publish(grid)
        grid.data = [1] * 400
        self.esdf.publish(grid)
        cloud = PointCloud2()
        cloud.header.frame_id = 'map'; cloud.header.stamp = stamp
        cloud.height = 1; cloud.width = 1
        cloud.fields = [PointField(name=name, offset=index * 4, datatype=PointField.FLOAT32, count=1)
                        for index, name in enumerate(('x', 'y', 'z'))]
        cloud.point_step = cloud.row_step = 12
        cloud.is_dense = True; cloud.data = struct.pack('<fff', .25, .25, .2)
        self.obstacles.publish(cloud)
        lio = LioInfo(); lio.header.frame_id = 'map'; lio.header.stamp = stamp
        lio.tracking_valid = True; self.lio.publish(lio)

    @staticmethod
    def sdk_resume(request, response):
        response.success = True
        response.message = 'offline SDK resume accepted'
        return response

    def until(self, condition, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
            if condition():
                return
            for process in self.processes:
                if process.poll() is not None:
                    self.fail('child exited: ' + self.log_output())
        self.fail('timed out: ' + self.log_output())

    def log_output(self):
        lines = []
        for log in self.logs:
            log.flush(); log.seek(0); lines.append(log.read()[-3000:])
        return '\n'.join(lines)

    def rpc(self, **payload):
        future = self.pool.submit(self.bridge.request, payload)
        self.until(future.done)
        return future.result()

    def edit(self, request, operation, point='', owner='task', **kwargs):
        return self.rpc(op='manage_lidar_queue_v2', request_id=request, owner_id=owner,
                        operation=operation, waypoint_id=point, clear_intermediates=False,
                        x=2.0, y=0.0, has_yaw=False, yaw=0.0, reason='offline test', **kwargs)

    def trigger(self, name):
        client = self.node.create_client(Trigger, name)
        self.until(client.service_is_ready)
        future = client.call_async(Trigger.Request())
        self.until(future.done)
        return future.result()

    def test_original_contract_atomic_append_receipts_and_native_progress(self):
        first = self.edit('set-a', 2, 'A')
        self.assertTrue(first.get('accepted'), first)
        self.until(lambda: bool(self.goals and self.goals[-1].active))
        active = self.goals[-1]
        self.assertFalse(active.queue_has_yaw)
        self.controller.publish(String(data=json.dumps({
            'session_id': active.session_id, 'generation': active.generation,
            'has_goal': True, 'has_path': True, 'progress_m': 0.25,
            'mode': 'tracking', 'reason': 'tracking'})))
        self.until(lambda: bool(self.states and
                   (self.states[-1].get('active_goal') or {}).get('progress') == 0.25))
        receipt = self.rpc(op='query_lidar_goal', goal_id='set-a')
        self.assertEqual(receipt['status'], 'tracking')
        self.assertEqual(receipt['progress'], 0.25)
        appended = self.edit('append-b', 5, 'B')
        self.assertTrue(appended.get('accepted'), appended)
        state = appended['waypoint_queue']
        self.assertEqual([p['id'] for p in state['intermediates']], ['A'])
        self.assertEqual(state['final_goal']['id'], 'B')
        self.assertEqual(self.goals[-1].generation, active.generation)
        duplicate = self.edit('append-b', 5, 'B')
        self.assertEqual(duplicate['waypoint_queue']['revision'], state['revision'])
        # Reach only the old final: B must become active, not task-complete.
        event = NavigationProgress(); event.header.frame_id = 'map'
        event.session_id = active.session_id; event.generation = active.generation
        event.reached = True; event.reason = 'goal_reached'; self.progress.publish(event)
        self.until(lambda: self.goals[-1].generation != active.generation)
        current = self.rpc(op='query_lidar_goal', goal_id='append-b')
        self.assertNotEqual(current.get('status'), 'reached')
        final = self.goals[-1]
        self.controller.publish(String(data=json.dumps({
            'session_id': active.session_id, 'generation': active.generation,
            'has_goal': True, 'has_path': True, 'progress_m': 99.0,
            'mode': 'tracking', 'reason': 'old_generation'})))
        count = len(self.states)
        self.until(lambda: len(self.states) > count + 2)
        current = self.rpc(op='query_lidar_goal', goal_id='append-b')
        self.assertNotEqual(current.get('progress'), 99.0)
        event.generation = final.generation; self.progress.publish(event)
        self.until(lambda: not self.goals[-1].active)
        current = self.rpc(op='query_lidar_goal', goal_id='append-b')
        self.assertEqual(current.get('status'), 'reached', current)
        # The ESDF + obstacle image retains the original geometry/token contract.
        self.until(lambda: self.bridge.observe(include_image=True, view='fused').get('ok'), 12)
        observed = self.rpc(op='observe_lidar', include_image=True, view='fused')
        self.assertTrue(observed.get('ok'), observed)
        self.assertIn('image_base64', observed)
        self.assertIn('plot_rect', observed['views']['fused'])
        self.assertEqual(observed['source_topics'], ['/esdf_map', '/dynamic_obstacles'])
        self.assertFalse(self.rpc(op='observe_lidar', include_image=True, view='grid')['ok'])

    def test_scope_cancel_and_manual_flags_not_historical_reason(self):
        first = self.edit('owner-one-point', 1, 'one', owner='owner-one')
        self.assertTrue(first.get('accepted'), first)
        second = self.edit('owner-two-final', 2, 'two', owner='owner-two')
        self.assertTrue(second.get('accepted'), second)
        stopped = self.rpc(op='cancel_lidar_goal', owner_id='owner-one', goal_id='', reason='scope test')
        self.assertTrue(stopped.get('ok'), stopped)
        current = self.rpc(op='query_lidar_goal', goal_id='owner-two-final')
        self.assertEqual(current['waypoint_queue']['final_goal']['id'], 'two')
        self.manual.publish(String(data=json.dumps({'manual_latched': False, 'remote_active': False,
                                                   'sdk_paused': False, 'reason': 'manual_takeover'})))
        self.until(lambda: bool(self.states and not self.states[-1].get('manual_latched')))
        third = self.edit('historical-reason', 1, 'three', owner='owner-two')
        self.assertTrue(third.get('accepted'), third)
        self.manual.publish(String(data=json.dumps({'manual_latched': True, 'remote_active': True,
                                                   'sdk_paused': False})))
        self.until(lambda: bool(self.states and self.states[-1].get('manual_latched')))
        rejected = self.edit('manual-blocked', 2, 'blocked')
        self.assertFalse(rejected.get('accepted'), rejected)
        self.manual.publish(String(data='{}'))
        count = len(self.states)
        self.until(lambda: len(self.states) > count + 2)
        self.assertTrue(self.states[-1].get('manual_latched'))
        paused = self.trigger('/g1/navigation/pause')
        self.assertTrue(paused.success, paused.message)
        resumed = self.trigger('/g1/navigation/resume')
        self.assertTrue(resumed.success, resumed.message)
        self.until(lambda: not self.states[-1].get('operator_paused'))
        self.assertFalse(self.states[-1]['waypoint_queue']['has_final'])
        # A successful SDK reply cannot erase a still-active remote observation.
        still_remote = self.edit('remote-after-resume', 2, 'blocked-again')
        self.assertFalse(still_remote.get('accepted'), still_remote)

    def test_arm_clear_after_sdk_hold_without_manual_step_history(self):
        self.start('mpc_tracking', 'forward_path_tracking', '-p', 'queue.enabled:=true')
        goal_pub = self.node.create_publisher(PoseStamped, '/g1/goal_pose', 10)
        trajectory_pub = self.node.create_publisher(MincoTrajectory, '/minco_trajectory', 10)
        self.until(lambda: goal_pub.get_subscription_count() > 0 and
                   trajectory_pub.get_subscription_count() > 0 and self.bridge.clear_for_arm_client.service_is_ready())
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = 2.0
        pose.pose.orientation.w = 1.0
        goal_pub.publish(pose)
        self.until(lambda: self.goals and self.goals[-1].active and
                   (self.bridge.tracker_cache or {}).get('has_goal') and
                   self.bridge.tracker_cache['generation'] == self.goals[-1].generation)
        goal = self.goals[-1]
        trajectory = MincoTrajectory()
        trajectory.header.frame_id = 'map'
        trajectory.header.stamp = self.node.get_clock().now().to_msg()
        trajectory.navigation_session = goal.session_id
        trajectory.navigation_generation = goal.generation
        trajectory.tail_position = [2.0, 0.0, 0.0]
        trajectory.piece_n = 1
        trajectory.times = [4.0]
        trajectory_pub.publish(trajectory)
        self.until(lambda: self.bridge.tracker_cache.get('has_path'))

        # Reserving the arm inhibits walking while the direct-move history is empty.
        hold = String(data=json.dumps({
            'manual_latched': False, 'remote_active': False, 'manual_step': None,
            'sdk_status_fresh': True, 'sdk_paused': True, 'sdk_explicitly_paused': False,
            'arm_velocity_inhibited': True, 'control_enabled': True}))
        self.node.create_timer(.05, lambda: self.manual.publish(hold))
        self.until(lambda: not self.goals[-1].active and
                   self.bridge.tracker_cache.get('generation') == self.goals[-1].generation)
        held_generation = self.goals[-1].generation
        self.assertGreater(held_generation, goal.generation)

        # Model preemption after Foxy sends the request, before it registers the future.
        # An unguarded response lookup loses the reply. A serialized lookup runs after
        # registration when the bounded wait expires.
        response_lookup = threading.Event()

        class DelayedRegistration(dict):
            def __setitem__(self, sequence, value):
                response_lookup.wait(.75)
                super().__setitem__(sequence, value)

            def __getitem__(self, sequence):
                try:
                    return super().__getitem__(sequence)
                finally:
                    response_lookup.set()

        with patch.object(self.bridge.clear_for_arm_client, '_pending_requests', DelayedRegistration()):
            future = self.pool.submit(self.bridge.clear_for_arm, threading.Event())
            self.until(future.done)
        self.assertTrue(response_lookup.is_set())
        result = future.result()
        self.assertTrue(result.get('ok'), result)
        self.assertEqual(result['session_id'], goal.session_id)
        self.assertGreater(result['generation'], held_generation)
        tracker = self.bridge.tracker_cache
        self.assertEqual((tracker['session_id'], tracker['generation']),
                         (result['session_id'], result['generation']))
        self.assertFalse(tracker['has_goal'])
        self.assertFalse(tracker['has_path'])

    def cleanup(self):
        for process in self.processes:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
        for process in self.processes:
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill(); process.wait(timeout=2)
        if hasattr(self, 'bridge'):
            self.bridge.close()
        if hasattr(self, 'pool'):
            self.pool.shutdown(wait=True)
        if hasattr(self, 'node'):
            self.node.destroy_node()
        if ENABLED and rclpy.ok():
            rclpy.shutdown()
        for log in self.logs:
            log.close()
        self.temp.cleanup()


if __name__ == '__main__':
    unittest.main()
