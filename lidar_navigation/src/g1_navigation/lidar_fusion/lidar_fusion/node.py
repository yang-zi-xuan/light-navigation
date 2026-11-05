"""ROS Foxy adapter. Does not publish hand-controller or actuator commands.

Map images are drawn by the C++ fusion_map_renderer node; this process keeps the
control, queue and receipt logic and only embeds the renderer's latest snapshot.
"""
import json
import math
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from sensor_msgs.msg import PointCloud2
from sdf_interfaces.msg import SdfMap
from point_lio_enhance.msg import LioInfo
from plan_interfaces.msg import NavigationGoal, NavigationControl, NavigationEvent
from plan_interfaces.srv import SubmitNavigationGoal, QueryNavigationGoal, CancelNavigationGoal, ManageFusionWaypointQueue
from .core import FusionState
from .cloud import history_count


def stamp_ns(stamp):
    return stamp.sec * 1000000000 + stamp.nanosec


def encoded(value):
    return json.dumps(value, ensure_ascii=False, separators=(',', ':'), allow_nan=False)


class NavigationManager(Node):
    def __init__(self):
        super().__init__('g1_navigation_manager')
        self.core = FusionState()
        self.lock = threading.RLock()
        self.gids = {}
        self.sources_present = False
        self.sources_conflicting = False
        self.source_counts = {}
        self.last_health_report = -math.inf
        self.observation_degraded = False
        self.last_graph_check = -math.inf
        self.stop_until = 0.0
        self.snapshot_number = 0
        self.last_snapshot = None
        self.render_views = None  # latest /g1/navigation/map/views, parsed
        self.operator_paused = False
        self.stop_requested = False
        self.declare_parameter('snapshot_hz', 1.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'g1_base_link')
        self.declare_parameter('goal_ack_timeout_s', 3.0)
        self.declare_parameter('planning_timeout_s', 30.0)
        self.latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.control_pub = self.create_publisher(NavigationControl, '/g1/navigation/control', self.latched)
        self.goal_pub = self.create_publisher(NavigationGoal, '/g1/navigation/goal', 10)
        self.state_pub = self.create_publisher(String, '/g1/navigation/state', self.latched)
        self.snapshot_pub = self.create_publisher(String, '/g1/navigation/snapshot', self.latched)
        self.create_subscription(Odometry, '/Odometry_to_base_link', self._odom, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/g1/navigation/local_grid', self._grid, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/static_history_obstacles', self._history, self.latched)
        self.create_subscription(SdfMap, '/sdf_map', self._planning_map, self.latched)
        self.create_subscription(LioInfo, '/point_lio_enhance/lio_info', self._lio, qos_profile_sensor_data)
        self.create_subscription(String, '/g1/navigation/map/views', self._render_views, self.latched)
        self.create_subscription(String, '/g1/navigation/bridge_state', self._bridge, 10)
        self.create_subscription(NavigationEvent, '/g1/navigation/events', self._event, 50)
        self.create_subscription(Path, '/g1/navigation/active_path', self._planned, 1)
        self.create_service(SubmitNavigationGoal, '/g1/navigation/submit', self._submit)
        self.create_service(QueryNavigationGoal, '/g1/navigation/query', self._query)
        self.create_service(CancelNavigationGoal, '/g1/navigation/cancel', self._cancel)
        self.create_service(ManageFusionWaypointQueue, '/g1/navigation/manage_queue', self._manage_queue)
        # New clients require the preserve/clear choice. An old manager cannot
        # expose this endpoint and silently execute its previous clear policy.
        self.create_service(ManageFusionWaypointQueue, '/g1/navigation/manage_queue_v2', self._manage_queue)
        self.create_service(Trigger, '/g1/navigation/pause', self._pause)
        self.resume_group = ReentrantCallbackGroup()
        self.resume_client = self.create_client(Trigger, '/g1/navigation/bridge_resume',
                                                callback_group=self.resume_group)
        self.create_service(Trigger, '/g1/navigation/resume', self._resume,
                            callback_group=self.resume_group)
        self.create_timer(.05, self._tick)
        hz = float(self.get_parameter('snapshot_hz').value)
        if not math.isfinite(hz) or hz <= 0:
            raise ValueError('snapshot_hz must be finite and positive')
        self.snapshot_group = MutuallyExclusiveCallbackGroup()
        self.create_timer(1.0/hz, self._snapshot, callback_group=self.snapshot_group)

    def _identity(self, name, info):
        if info is None:
            return
        gid = bytes(getattr(info, 'publisher_gid', getattr(info, 'endpoint_gid', [])))
        if gid and any(gid):
            self.gids[name] = gid

    def _odom(self, msg, info=None):
        if msg.header.frame_id != 'map' or msg.child_frame_id != self.get_parameter('base_frame').value:
            return
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)) or abs(
                q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > .05:
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        with self.lock:
            self._identity('odometry', info)
            self.core.update_pose(msg.pose.pose.position.x, msg.pose.pose.position.y,
                                  yaw, stamp_ns(msg.header.stamp))

    def _grid(self, msg):
        if msg.header.frame_id != 'map':
            return
        q = msg.info.origin.orientation
        if abs(q.x)+abs(q.y)+abs(q.z) > 1e-8:
            return  # Native map cells must remain axis aligned.
        with self.lock:
            self.core.update_grid(msg.info.width, msg.info.height, msg.info.resolution,
                                  msg.info.origin.position.x, msg.info.origin.position.y,
                                  msg.data, stamp_ns(msg.header.stamp))

    def _history(self, msg):
        if (msg.header.frame_id != 'map' or msg.header.stamp.sec < 0 or
                not 0 <= msg.header.stamp.nanosec < 1000000000):
            return
        source_stamp = stamp_ns(msg.header.stamp)
        with self.lock:
            session = self.core.session_id
            if source_stamp > self.get_clock().now().nanoseconds+50000000:
                return
        try:
            count = history_count(msg)
        except (ValueError, TypeError, AttributeError):
            self.get_logger().warning('Invalid upstream history projection')
            return
        with self.lock:
            if self.core.session_id == session:
                self.core.update_history(count, source_stamp)

    def _planning_map(self, msg):
        if msg.header.frame_id != 'map':
            return
        # The distance field starts from a blank map. Its positive values are
        # planning clearance, not evidence that a region was observed free.
        with self.lock:
            self.core.update_planning_bounds(msg.map_size.x, msg.map_size.y,
                msg.scale, msg.origin.x, msg.origin.y, stamp_ns(msg.header.stamp))

    def _render_views(self, msg):
        try:
            value = json.loads(msg.data)
        except ValueError:
            self.get_logger().warning('Invalid map renderer output')
            return
        if isinstance(value, dict):
            with self.lock:
                self.render_views = value

    def _lio(self, msg, info=None):
        with self.lock:
            self._identity('lio', info)
            age = (self.get_clock().now().nanoseconds-stamp_ns(msg.header.stamp))/1e9
            self.core.update_lio(msg.tracking_valid and -.05 <= age <= 2)

    def _bridge(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                self.core.update_bridge(value)
        except (ValueError, TypeError):
            self.get_logger().warning('Invalid navigation bridge state')

    def _event(self, msg):
        if msg.header.frame_id != 'map':
            return
        value = {name: getattr(msg, name) for name in ('map_session_id', 'goal_id', 'generation',
                 'control_epoch', 'state', 'reason', 'has_endpoint', 'endpoint_x', 'endpoint_y', 'progress')}
        with self.lock:
            if self.core.event(value) and msg.state == 'failed':
                self.stop_until = time.monotonic()+.15
                self._control(False, 'planning_failed', force=True)
            self._dispatch_queue_goals()

    def _planned(self, msg):
        if msg.header.frame_id == 'map':
            if not all(math.isfinite(v) and abs(v) <= 1e6 for p in msg.poses
                       for v in (p.pose.position.x, p.pose.position.y)):
                return
            with self.lock:
                if msg.poses and (self.core.bridge.get('manual_latched') or self.operator_paused):
                    return
                self.core.planned_path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def _control(self, enabled, reason, force=False):
        signature = (enabled, self.core.session_id, self.core.epoch, self.core.generation, reason)
        if not force and signature == self.core.last_control_signature:
            return
        msg = NavigationControl()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.map_session_id, msg.control_epoch = self.core.session_id, self.core.epoch
        msg.generation, msg.enabled, msg.reason = self.core.generation, enabled, reason
        # Repeat the explicit route instruction so depth-one subscribers cannot
        # miss it. Consumers discard once per replacement target goal ID.
        msg.discard_previous_path = self.core.discard_path_generation == self.core.generation
        msg.replacement_goal_id = ((self.core.pending_id or self.core.active_id or '')
                                   if msg.enabled or msg.discard_previous_path else '')
        self.control_pub.publish(msg)
        self.core.last_control_signature = signature

    def _submit(self, request, response):
        with self.lock:
            value = {name: getattr(request, name) for name in ('owner_id', 'goal_id', 'map_session_id',
                     'control_epoch', 'x', 'y', 'has_yaw', 'yaw', 'reason')}
            duplicate = request.goal_id in self.core.records
            if self.operator_paused or self.sources_conflicting or time.monotonic() < self.stop_until:
                result = {'ok': False, 'accepted': False, 'error': 'control_barrier'}
            else:
                result = self.core.submit(value, self.get_clock().now().nanoseconds)
            response.accepted, response.result_json = bool(result.get('accepted')), encoded(result)
            if response.accepted and not duplicate:
                self.stop_requested = False
                self._control(True, 'new_target', force=True)
                self._publish_goal(result)
        return response

    def _publish_goal(self, result):
        msg = NavigationGoal()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        for name in ('map_session_id', 'goal_id', 'generation', 'control_epoch', 'x', 'y', 'has_yaw', 'yaw'):
            setattr(msg, name, result[name])
        self.goal_pub.publish(msg)

    def _dispatch_queue_goals(self):
        for result in self.core.take_queue_dispatches():
            self.stop_requested = False
            if not self._execution_enabled():
                self.core.invalidate('queue_execution_barrier')
                self._control(False, 'queue_execution_barrier', force=True)
                break
            self._control(True, 'queue_target', force=True)
            self._publish_goal(result)

    def _manage_queue(self, request, response):
        with self.lock:
            value = {name: getattr(request, name) for name in ('owner_id', 'request_id', 'map_session_id',
                'control_epoch', 'operation', 'clear_intermediates', 'waypoint_id', 'x', 'y', 'has_yaw', 'yaw', 'before_id', 'ids', 'reason')}
            value['ids'] = list(value['ids'])
            before = self.core.generation
            if self.operator_paused or self.sources_conflicting or time.monotonic() < self.stop_until:
                result = {'ok': False, 'accepted': False, 'error': 'control_barrier'}
            else:
                result = self.core.manage_queue(value, self.get_clock().now().nanoseconds)
            if result.get('accepted'):
                self._dispatch_queue_goals()
                if self.core.generation != before and not (self.core.pending_id or self.core.active_id):
                    self.stop_requested = True
                    self._control(False, 'queue_waiting_final', force=True)
            response.accepted, response.result_json = bool(result.get('accepted')), encoded(result)
        return response

    def _query(self, request, response):
        with self.lock:
            response.result_json = encoded(self.core.query(request.goal_id))
        return response

    def _cancel(self, request, response):
        with self.lock:
            before = self.core.generation
            response.cancelled = self.core.cancel(request.owner_id, request.goal_id, request.reason)
            if response.cancelled and self.core.generation != before:
                self.stop_requested = not bool(self.core.pending_id or self.core.active_id)
                self._control(False, request.reason or 'cancelled', force=True)
                self._dispatch_queue_goals()
            response.result_json = encoded({'ok': True, 'cancelled': response.cancelled,
                                             'goal_id': request.goal_id})
        return response

    def _resume(self, request, response):
        if not self.resume_client.service_is_ready():
            response.success, response.message = False, 'SDK bridge resume service unavailable'
            return response
        future = self.resume_client.call_async(Trigger.Request())
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(2.0):
            response.success, response.message = False, 'Resume outcome unknown; inspect bridge state'
            return response
        try:
            result = future.result()
            response.success, response.message = result.success, result.message
            if result.success:
                with self.lock:
                    self.operator_paused = False
                    # Explicit resume clears known cancelled work. A later new
                    # request may start normally without an epoch permission.
                    self.core.invalidate('operator_resume')
                    self.core.owner_id = None
                    self.stop_until = time.monotonic()+.25
                    self._control(False, 'operator_resume', force=True)
        except Exception as exc:
            response.success, response.message = False, str(exc)
        return response

    def _pause(self, request, response):
        with self.lock:
            self.operator_paused = True
            self.core.invalidate('operator_pause')
            self._control(False, 'operator_pause', force=True)
        response.success, response.message = True, 'Automatic goals paused; mapping and handheld remain active'
        return response

    def _tick(self):
        with self.lock:
            # Foxy Python callbacks do not receive MessageInfo. Track endpoint
            # identities through the supported graph API instead.
            if time.monotonic()-self.last_graph_check >= .1:
                self.last_graph_check = time.monotonic()
                self.sources_present = True
                conflicting = False
                for name, topic in [('odometry', '/Odometry_to_base_link'),
                                    ('lio', '/point_lio_enhance/lio_info')]:
                    endpoints = self.get_publishers_info_by_topic(topic)
                    self.source_counts[name] = len(endpoints)
                    if len(endpoints) != 1:
                        self.sources_present = False
                        conflicting = conflicting or len(endpoints) > 1
                    else:
                        self._identity(name, endpoints[0])
                if conflicting and not self.sources_conflicting:
                    # An actual simultaneous-source conflict invalidates the
                    # current coordinate state and known work until resolved.
                    self.core.reset('ambiguous_localization_publishers')
                    self.stop_until = time.monotonic()+.15
                    self.get_logger().error('Conflicting localization publishers: '+encoded(self.source_counts))
                self.sources_conflicting = conflicting
            now_ns = self.get_clock().now().nanoseconds
            if self.core.expire_pending(float(self.get_parameter('goal_ack_timeout_s').value),
                                         float(self.get_parameter('planning_timeout_s').value)):
                self.stop_requested = True
                self.stop_until = time.monotonic()+.15
                self._control(False, 'navigation_ack_timeout', force=True)
            # Stream health is diagnostic. Native planner/tracker input checks
            # remain in their own implementation; no fused LIO/SDK freshness
            # or observer drawing-grid lease is required for motion.
            enabled = self._execution_enabled()
            self._control(enabled, 'radar_execution' if enabled else self.core.reason, force=True)
            state = self._state(now_ns)
            degraded = not all(state['health'].values()) or not self.sources_present
            if degraded and (not self.observation_degraded or time.monotonic()-self.last_health_report >= 5):
                self.last_health_report = time.monotonic()
                self.get_logger().warning('Observer health degraded; execution checked by radar: '+encoded({
                    'health': state['health'], 'ages': state['observation_ages'],
                    'publishers': self.source_counts, 'execution_enabled': enabled}))
            elif not degraded and self.observation_degraded:
                self.get_logger().info('Observer health recovered; accepted goal unchanged')
            self.observation_degraded = degraded
            if self.last_snapshot:
                state['snapshot_id'] = self.last_snapshot['snapshot_id']
            self.state_pub.publish(String(data=encoded(state)))

    def _execution_enabled(self):
        return (self.core.execution_authorized() and not self.operator_paused and not self.stop_requested
                and not self.sources_conflicting and time.monotonic() >= self.stop_until)

    def _state(self, now_ns):
        state = self.core.state(now_ns)
        state.update(ready=state['ready'] and not self.sources_conflicting and not self.operator_paused
                     and time.monotonic() >= self.stop_until,
                     execution_enabled=self._execution_enabled(),
                     observer_sources_present=self.sources_present,
                     observer_source_counts=dict(self.source_counts),
                     operator_paused=self.operator_paused)
        if self.operator_paused:
            state.update(status='paused', reason='operator_pause')
        return state

    def _snapshot(self):
        with self.lock:
            now_ns = self.get_clock().now().nanoseconds
            self.snapshot_number += 1
            state = self._state(now_ns)
            state.update(snapshot_id=self.core.session_id+':'+str(self.snapshot_number),
                         rendered_stamp_ns=now_ns, images={}, views={})
            session_id = self.core.session_id
            rendered = self.render_views
        # Images come from fusion_map_renderer as base64 PNGs paired with their
        # geometry in one message. A frame of another map session is never shown.
        current = (isinstance(rendered, dict) and rendered.get('session_id') == session_id and
                   isinstance(rendered.get('images'), dict))
        for view in ('overview', 'local'):
            if current and view in rendered['images'] and isinstance(rendered.get(view), dict):
                state['images'][view] = rendered['images'][view]
                state['views'][view] = rendered[view]
            else:
                reason = (rendered or {}).get(view+'_error') if isinstance(rendered, dict) else None
                state.setdefault('render_errors', {})[view] = reason or (
                    'renderer_session_mismatch' if isinstance(rendered, dict) else 'renderer_unavailable')
        if current:
            state['renderer'] = {name: rendered.get(name) for name in ('sequence', 'rendered_stamp_ns', 'render_ms')}
        with self.lock:
            if self.core.session_id != session_id:
                return
            self.last_snapshot = state
        self.snapshot_pub.publish(String(data=encoded(state)))


def main(args=None):
    rclpy.init(args=args)
    node = NavigationManager()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        with node.lock:
            node.core.invalidate('manager_shutdown')
            node._control(False, 'manager_shutdown', force=True)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
