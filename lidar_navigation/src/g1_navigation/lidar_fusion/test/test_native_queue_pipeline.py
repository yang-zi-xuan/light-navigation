"""Original Codex RPCs against local native queue + observer + renderer.

Only synthetic sensors in ROS domain 191 on loopback; no SDK or hardware node.
"""
import concurrent.futures
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

ENABLED = os.getenv('RUN_ROS_NATIVE_QUEUE_TESTS') == '1'
if ENABLED:
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from nav_msgs.msg import Odometry, OccupancyGrid
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from point_lio_enhance.msg import LioInfo
    from plan_interfaces.msg import NavigationGoal, NavigationProgress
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
        self.display = self.node.create_publisher(OccupancyGrid, '/esdf_map', latched)
        self.lio = self.node.create_publisher(LioInfo, '/point_lio_enhance/lio_info', qos_profile_sensor_data)
        self.node.create_service(Trigger, '/g1/navigation/bridge_resume', self.sdk_resume)
        self.node.create_timer(.1, self.sensors)
        self.start('navigation_bridge', 'waypoint_queue', '-p', 'codex_adapter:=true',
                   '-p', 'queue.preview_enabled:=false')
        self.start('lidar_fusion', 'navigation_manager', '-p', 'snapshot_hz:=5.0')
        self.start('fusion_map_renderer', 'fusion_map_renderer',
                   '-r', '/g1/navigation/active_path:=/g1/controller/reference_path')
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
        self.grid.publish(grid); self.display.publish(grid)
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
        # Native image + original geometry/token contract is still available.
        self.until(lambda: bool(self.bridge.snapshot_cache and self.bridge.snapshot_cache.get('images')), 12)
        observed = self.rpc(op='observe_lidar', include_image=True, view='overview')
        self.assertTrue(observed.get('ok'), observed)
        self.assertIn('image_base64', observed)
        self.assertIn('plot_rect', observed['views']['overview'])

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
