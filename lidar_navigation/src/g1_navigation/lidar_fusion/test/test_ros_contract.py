"""ROS transport acceptance, isolated domain only; no planner or actuator bridge.

Run after building the overlay with RUN_ROS_FUSION_TESTS=1,
ROS_DOMAIN_ID=189 and ROS_LOCALHOST_ONLY=1. Ordinary offline discovery skips it.
"""
import json
import base64
import os
from pathlib import Path
import sys
import threading
import struct
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import PointCloud2, PointField
    from sdf_interfaces.msg import SdfMap
    from point_lio_enhance.msg import LioInfo
    from plan_interfaces.msg import NavigationGoal, NavigationControl, NavigationEvent
    from plan_interfaces.srv import SubmitNavigationGoal, QueryNavigationGoal, CancelNavigationGoal
    from lidar_fusion.node import NavigationManager
    ROS_READY = True
except ImportError:
    ROS_READY = False


@unittest.skipUnless(ROS_READY and os.getenv('RUN_ROS_FUSION_TESTS') == '1',
                     'requires built ROS overlay and explicit isolated-test opt-in')
class RosContract(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.getenv('ROS_LOCALHOST_ONLY'), '1')
        self.assertIn(int(os.getenv('ROS_DOMAIN_ID', '-1')), range(181, 191))
        rclpy.init()
        self.manager = NavigationManager()
        self.fixture = Node('fusion_contract_fixture')
        self.epoch, self.manual, self.x = 71, False, 0.0
        self.states, self.goals, self.controls = [], [], []
        self.bridge_pub = self.fixture.create_publisher(String, '/g1/navigation/bridge_state', 10)
        self.odom_pub = self.fixture.create_publisher(Odometry, '/Odometry_to_base_link', qos_profile_sensor_data)
        self.grid_pub = self.fixture.create_publisher(OccupancyGrid, '/g1/navigation/local_grid', qos_profile_sensor_data)
        self.lio_pub = self.fixture.create_publisher(LioInfo, '/point_lio_enhance/lio_info', qos_profile_sensor_data)
        self.event_pub = self.fixture.create_publisher(NavigationEvent, '/g1/navigation/events', 10)
        self.fixture.create_subscription(String, '/g1/navigation/state',
                                         lambda m: self.states.append(json.loads(m.data)), 10)
        self.fixture.create_subscription(NavigationGoal, '/g1/navigation/goal', self.goals.append, 10)
        self.fixture.create_subscription(NavigationControl, '/g1/navigation/control', self.controls.append,
                                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.fixture.create_service(Trigger, '/g1/navigation/bridge_resume', self.resume_bridge)
        self.fixture.create_timer(.04, self.feed)
        self.submit_client = self.fixture.create_client(SubmitNavigationGoal, '/g1/navigation/submit')
        self.query_client = self.fixture.create_client(QueryNavigationGoal, '/g1/navigation/query')
        self.cancel_client = self.fixture.create_client(CancelNavigationGoal, '/g1/navigation/cancel')
        self.pause_client = self.fixture.create_client(Trigger, '/g1/navigation/pause')
        self.resume_client = self.fixture.create_client(Trigger, '/g1/navigation/resume')
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.fixture)
        self.executor.add_node(self.manager)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        # Synchronize synthetic inputs before testing their later loss.
        self.until(lambda: self.states and self.states[-1]['ready'] and
                   self.states[-1].get('pose') and self.states[-1]['health']['map'])

    def tearDown(self):
        self.executor.shutdown(timeout_sec=3)
        self.thread.join(3)
        self.fixture.destroy_node()
        self.manager.destroy_node()
        rclpy.shutdown()

    def until(self, predicate, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(.01)
        self.fail('ROS contract condition timed out')

    def feed(self):
        stamp = self.fixture.get_clock().now().to_msg()
        bridge = dict(boot_id='contract-sdk', control_epoch=self.epoch,
                      ready=not self.manual, manual_latched=self.manual,
                      remote_active=self.manual, remote_fresh=getattr(self, 'remote_fresh', True),
                      sdk_status_fresh=True, reason='manual_takeover' if self.manual else 'ready')
        if not getattr(self, 'drop_observer_bridge', False):
            self.bridge_pub.publish(String(data=json.dumps(bridge)))
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = 'map', 'g1_base_link'
        odom.header.stamp = stamp
        odom.pose.pose.position.x = self.x
        odom.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(odom)
        grid = OccupancyGrid()
        grid.header.frame_id, grid.header.stamp = 'map', stamp
        grid.info.width, grid.info.height, grid.info.resolution = 2, 2, .1
        grid.info.origin.orientation.w = 1.0
        grid.data = [100, 0, -1, 100]
        if not getattr(self, 'drop_observer_grid', False):
            self.grid_pub.publish(grid)
        lio = LioInfo()
        lio.header.frame_id, lio.header.stamp = 'map', stamp
        lio.tracking_valid = True
        self.lio_pub.publish(lio)

    def resume_bridge(self, request, response):
        self.epoch += 1
        self.manual = False
        response.success, response.message = True, 'explicit test resume'
        return response

    def call(self, client, request):
        self.assertTrue(client.wait_for_service(timeout_sec=3))
        future = client.call_async(request)
        self.until(future.done)
        self.assertIsNone(future.exception())
        return future.result()

    def submit(self, goal_id, x=2.0, epoch=None, owner='contract-task', session=None):
        request = SubmitNavigationGoal.Request()
        request.owner_id, request.goal_id = owner, goal_id
        request.map_session_id = self.states[-1]['map_session_id'] if session is None else session
        request.control_epoch = self.epoch if epoch is None else epoch
        request.x, request.y = x, 1.0
        request.has_yaw, request.yaw, request.reason = False, 0.0, 'ROS contract test'
        return self.call(self.submit_client, request)

    def query(self, goal_id):
        request = QueryNavigationGoal.Request()
        request.goal_id = goal_id
        return json.loads(self.call(self.query_client, request).result_json)

    def test_goal_identity_idempotence_manual_mapping_and_explicit_resume(self):
        accepted = self.submit('A')
        self.assertTrue(accepted.accepted, accepted.result_json)
        record = json.loads(accepted.result_json)
        self.until(lambda: len(self.goals) == 1)
        message = self.goals[0]
        for field in ('map_session_id', 'goal_id', 'generation', 'control_epoch', 'x', 'y', 'has_yaw', 'yaw'):
            self.assertEqual(getattr(message, field), record[field])
        self.assertEqual(message.header.frame_id, 'map')
        self.assertGreater(message.header.stamp.sec, 0)
        self.assertTrue(self.query('A')['found'])
        self.assertEqual(self.query('A')['generation'], message.generation)
        self.assertTrue(self.submit('A').accepted)
        time.sleep(.12)
        self.assertEqual(len(self.goals), 1, 'idempotent submit republished motion goal')

        event = NavigationEvent()
        event.header.frame_id = 'map'
        event.header.stamp = self.fixture.get_clock().now().to_msg()
        for name in ('map_session_id', 'goal_id', 'generation', 'control_epoch'):
            setattr(event, name, getattr(message, name))
        event.state, event.reason = 'tracking', 'fixture tracking'
        self.event_pub.publish(event)
        self.until(lambda: self.states[-1].get('active_goal') is not None)
        self.assertTrue(self.submit('B', 3.0).accepted)
        self.until(lambda: len(self.goals) == 2)
        self.assertGreater(self.goals[1].generation, message.generation)
        self.assertEqual(self.query('A')['status'], 'superseded')

        previous_epoch = self.epoch
        self.epoch += 1
        self.manual = True
        self.until(lambda: self.states[-1]['manual_latched'])
        self.until(lambda: self.controls and not self.controls[-1].enabled)
        self.assertEqual(self.query('B')['status'], 'cancelled')
        self.assertFalse(self.submit('late-model-result', epoch=previous_epoch).accepted)
        samples = self.states[-1]['trajectory_samples']
        self.x = 1.0
        self.until(lambda: self.states[-1]['pose']['x'] == 1.0)
        self.assertGreater(self.states[-1]['trajectory_samples'], samples)
        self.assertGreaterEqual(self.states[-1]['distances']['travelled_m'], 1.0)
        self.assertEqual(self.states[-1]['start']['x'], 0.0)
        self.assertFalse(self.states[-1]['ready'])

        self.assertTrue(self.call(self.resume_client, Trigger.Request()).success)
        self.until(lambda: self.states[-1]['ready'])
        self.assertEqual(len(self.goals), 2, 'resume resurrected an old target')
        self.assertTrue(self.submit('C', 4.0).accepted)
        self.until(lambda: len(self.goals) == 3)
        self.assertGreater(self.goals[-1].control_epoch, self.goals[1].control_epoch)
        cancel = CancelNavigationGoal.Request()
        cancel.owner_id, cancel.goal_id, cancel.reason = 'contract-task', 'C', 'test stopped'
        self.assertTrue(self.call(self.cancel_client, cancel).cancelled)
        self.assertEqual(self.query('C')['status'], 'cancelled')
        self.until(lambda: not self.controls[-1].enabled)


class ExecutionOwnershipContract(RosContract):
    test_goal_identity_idempotence_manual_mapping_and_explicit_resume = None

    def activate(self, goal_id):
        self.assertTrue(self.submit(goal_id).accepted)
        self.until(lambda: any(g.goal_id == goal_id for g in self.goals))
        message = next(g for g in self.goals if g.goal_id == goal_id)
        event = NavigationEvent()
        event.header.frame_id = 'map'
        event.header.stamp = self.fixture.get_clock().now().to_msg()
        for field in ('map_session_id', 'goal_id', 'generation', 'control_epoch'):
            setattr(event, field, getattr(message, field))
        event.state, event.reason = 'tracking', 'fixture accepted path'
        self.event_pub.publish(event)
        self.until(lambda: self.query(goal_id)['status'] == 'tracking')
        return message

    def test_display_and_status_observation_delays_do_not_cancel_radar_goal(self):
        message = self.activate('radar-owned')
        self.drop_observer_bridge = self.drop_observer_grid = True
        self.until(lambda: not self.states[-1]['health']['map'], timeout=5)
        self.assertFalse(self.states[-1]['health']['bridge'])
        self.assertTrue(self.states[-1]['ready'])
        self.assertTrue(self.states[-1]['execution_enabled'])
        self.assertTrue(self.controls[-1].enabled)
        self.assertEqual(self.query('radar-owned')['status'], 'tracking')
        self.assertEqual(self.states[-1]['generation'], message.generation)
        self.assertTrue(self.submit('unobserved-new-goal').accepted)
        self.drop_observer_bridge = self.drop_observer_grid = False
        self.until(lambda: self.states[-1]['ready'])
        self.assertEqual(self.query('radar-owned')['status'], 'superseded')
        self.until(lambda: len(self.goals) == 2)
        self.assertEqual(len(self.goals), 2, 'observer recovery must not republish a target')

    def test_missing_graph_observation_is_not_an_execution_failure(self):
        self.activate('graph-delay')
        original = self.manager.get_publishers_info_by_topic
        self.manager.get_publishers_info_by_topic = lambda _: []
        try:
            self.until(lambda: not self.states[-1]['observer_sources_present'])
            self.assertTrue(self.states[-1]['execution_enabled'])
            self.assertEqual(self.query('graph-delay')['status'], 'tracking')
        finally:
            self.manager.get_publishers_info_by_topic = original
        self.until(lambda: self.states[-1]['ready'])

    def test_source_gid_and_sdk_metadata_changes_do_not_cancel_current_goal(self):
        message = self.activate('metadata-only')
        session = self.states[-1]['map_session_id']
        self.manager.gids['odometry'] = b'old publisher identity'
        self.epoch += 2
        self.until(lambda: self.states[-1]['control_epoch'] == self.epoch)
        self.assertEqual(self.query('metadata-only')['status'], 'tracking')
        self.assertEqual(self.states[-1]['map_session_id'], session)
        self.assertEqual(self.states[-1]['generation'], message.generation)
        self.assertTrue(self.controls[-1].enabled)

    def test_explicit_discard_routes_current_goal_without_identity_permission(self):
        self.assertTrue(self.submit('single').accepted)
        self.until(lambda: any(g.goal_id == 'single' for g in self.goals))
        self.until(lambda: self.controls[-1].enabled and self.controls[-1].replacement_goal_id == 'single')
        self.assertFalse(self.controls[-1].discard_previous_path)
        with self.manager.lock:
            self.manager.core.discard_path_generation = self.manager.core.generation
            self.manager._control(True, 'explicit route replacement')
        self.until(lambda: self.controls[-1].discard_previous_path)
        self.assertEqual(self.controls[-1].replacement_goal_id, 'single')

    def test_duplicate_localization_source_still_fences_goal(self):
        before = self.activate('conflict')
        duplicate = self.fixture.create_publisher(Odometry, '/Odometry_to_base_link', qos_profile_sensor_data)
        try:
            self.until(lambda: self.query('conflict')['status'] == 'cancelled')
            self.assertEqual(self.query('conflict')['reason'], 'ambiguous_localization_publishers')
            self.until(lambda: not self.states[-1]['execution_enabled'])
            self.assertNotEqual(self.states[-1]['map_session_id'], before.map_session_id)
            self.assertIsNone(self.states[-1]['owner_id'])
        finally:
            self.fixture.destroy_publisher(duplicate)
        self.until(lambda: self.states[-1]['ready'])
        late = self.submit('late-model-after-conflict', session=before.map_session_id)
        self.assertTrue(late.accepted, late.result_json)
        # The exited owner of the cancelled target cannot lock out a new task.
        fresh = self.submit('new-task-after-conflict', owner='new-task')
        self.assertTrue(fresh.accepted, fresh.result_json)
        self.until(lambda: any(g.goal_id == 'new-task-after-conflict' for g in self.goals))
        self.assertEqual(len(self.goals), 3, 'conflict recovery resurrected the old target')


class AutomaticHandheldContract(RosContract):
    # Kept separate so planner-pipeline subclasses do not inherit these
    # transport-only fixtures and their simulated bridge transitions.
    test_goal_identity_idempotence_manual_mapping_and_explicit_resume = None

    def test_automatic_release_replans_without_remote_messages_or_resume_service(self):
        accepted = self.submit('before-manual')
        self.assertTrue(accepted.accepted, accepted.result_json)
        previous_epoch = self.epoch
        self.epoch += 1
        self.manual = True
        self.until(lambda: self.states[-1]['manual_latched'])
        self.assertEqual(self.states[-1]['reason'], 'manual_takeover')
        self.assertEqual(self.query('before-manual')['status'], 'cancelled')
        self.x = 1.0
        self.until(lambda: self.states[-1]['pose']['x'] == 1.0)
        self.epoch += 1
        self.manual = False
        self.remote_fresh = False
        self.until(lambda: self.states[-1]['ready'] and not self.states[-1]['remote_fresh'])
        self.assertEqual(self.states[-1]['bridge_reason'], 'ready')
        self.assertIsNone(self.states[-1]['active_goal'])
        self.assertIsNone(self.states[-1]['pending_goal'])
        self.assertEqual(len(self.goals), 1, 'release restored the previous goal')
        self.assertTrue(self.submit('old-decision', epoch=previous_epoch).accepted)
        self.assertTrue(self.submit('replanned-at-latest-pose', x=4.0).accepted)
        self.until(lambda: len(self.goals) == 3)

    def test_software_pause_remains_until_explicit_resume_after_handheld_release(self):
        self.assertTrue(self.call(self.pause_client, Trigger.Request()).success)
        self.until(lambda: self.states[-1]['operator_paused'])
        self.epoch += 1
        self.manual = True
        self.until(lambda: self.states[-1]['manual_latched'])
        self.epoch += 1
        self.manual = False
        self.remote_fresh = False
        self.until(lambda: not self.states[-1]['manual_latched'] and
                   self.states[-1]['control_epoch'] == self.epoch)
        self.assertTrue(self.states[-1]['operator_paused'])
        self.assertFalse(self.states[-1]['ready'])
        self.assertEqual(self.states[-1]['status'], 'paused')
        self.assertEqual(self.states[-1]['reason'], 'operator_pause')
        self.assertFalse(self.submit('paused-goal').accepted)
        self.assertTrue(self.call(self.resume_client, Trigger.Request()).success)
        self.until(lambda: self.states[-1]['ready'])


class RendererSnapshotContract(RosContract):
    test_goal_identity_idempotence_manual_mapping_and_explicit_resume = None

    def renderer_message(self, session, sequence=1):
        view = lambda name: dict(width=960, height=700, source_kind='esdf_grid', view=name)
        return dict(sequence=sequence, session_id=session, rendered_stamp_ns=5, render_ms=12.5,
                    overview=view('overview'), local=view('local'),
                    images=dict(overview=base64.b64encode(b'overview-png').decode(),
                                local=base64.b64encode(b'local-png').decode()))

    def test_renderer_output_is_embedded_and_foreign_sessions_are_never_shown(self):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        snapshots = []
        self.fixture.create_subscription(String, '/g1/navigation/snapshot',
            lambda msg: snapshots.append(json.loads(msg.data)), qos)
        self.until(lambda: snapshots)
        self.assertEqual(snapshots[-1]['render_errors']['overview'], 'renderer_unavailable')
        publisher = self.fixture.create_publisher(String, '/g1/navigation/map/views', qos)
        publisher.publish(String(data=json.dumps(self.renderer_message('another-session'))))
        self.until(lambda: snapshots[-1].get('render_errors', {}).get('overview') == 'renderer_session_mismatch')
        session = self.states[-1]['map_session_id']
        publisher.publish(String(data=json.dumps(self.renderer_message(session, 2))))
        self.until(lambda: snapshots[-1].get('images', {}).get('overview'))
        snapshot = snapshots[-1]
        self.assertEqual(base64.b64decode(snapshot['images']['overview']), b'overview-png')
        self.assertEqual(base64.b64decode(snapshot['images']['local']), b'local-png')
        self.assertEqual(snapshot['views']['local']['view'], 'local')
        self.assertEqual(snapshot['renderer'], dict(sequence=2, rendered_stamp_ns=5, render_ms=12.5))
        self.assertNotIn('render_errors', snapshot)
        self.assertEqual(self.goals, [])

    def test_history_count_and_planning_window_reach_state_without_decoding_points(self):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        history_pub = self.fixture.create_publisher(PointCloud2, '/static_history_obstacles', qos)
        planning_pub = self.fixture.create_publisher(SdfMap, '/sdf_map', qos)
        planning = SdfMap()
        planning.header.frame_id = 'map'
        planning.header.stamp = self.fixture.get_clock().now().to_msg()
        planning.map_size.x = planning.map_size.y = 1000
        planning.origin.x = planning.origin.y = -50.
        planning.scale = .1
        planning_pub.publish(planning)
        history = PointCloud2()
        history.header = planning.header
        history.width, history.height = 1, 1
        history.fields = [PointField(name='x', offset=0, datatype=7, count=1),
                          PointField(name='y', offset=4, datatype=7, count=1),
                          PointField(name='z', offset=8, datatype=7, count=1)]
        history.point_step = history.row_step = 12
        history.data = struct.pack('<fff', 3.25, 4.35, .2)
        history_pub.publish(history)
        self.until(lambda: self.states[-1].get('history', {}).get('active_columns') == 1)
        self.assertEqual(self.states[-1]['planning_bounds_m'], dict(xmin=-50, xmax=50, ymin=-50, ymax=50))
        source_stamp = self.states[-1]['history']['stamp_ns']
        # Same-source-time empty projection is valid on an upstream window update.
        history.width = 0
        history.point_step = history.row_step = 0
        history.fields = []
        history.data = b''
        history_pub.publish(history)
        self.until(lambda: self.states[-1].get('history', {}).get('active_columns') == 0)
        self.assertEqual(self.states[-1]['history']['stamp_ns'], source_stamp)
        self.assertEqual(self.goals, [])


if __name__ == '__main__':
    unittest.main()
