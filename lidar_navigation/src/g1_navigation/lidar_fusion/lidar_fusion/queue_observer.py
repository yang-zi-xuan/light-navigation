"""Read-only observation adapter for the native C++ navigation queue.

The queue owns goals, cancellation and execution. This process only combines
its reported state with sensor metadata and the existing C++ map renderer.
There are deliberately no command publishers, service clients or services.
"""
import copy
import json
import math
import threading
import time

from .cloud import history_count
from .core import FusionState


def stamp_ns(stamp):
    return stamp.sec * 1000000000 + stamp.nanosec


def encoded(value):
    return json.dumps(value, ensure_ascii=False, separators=(',', ':'), allow_nan=False)


def _object(value):
    """Detach incoming JSON and reject values that cannot be reported safely."""
    if not isinstance(value, dict):
        return None
    try:
        return json.loads(encoded(value))
    except (TypeError, ValueError, OverflowError):
        return None


class QueueObservationState:
    """ROS-independent aggregation; FusionState is used for observations only."""

    EXECUTION_FIELDS = (
        'map_session_id', 'control_epoch', 'generation', 'owner_id', 'active_id',
        'status', 'reason', 'ready', 'operator_paused', 'manual_latched',
        'remote_active', 'remote_fresh', 'sdk_status_fresh', 'bridge_reason',
        'waypoint_queue', 'active_goal', 'pending_goal', 'last_goal',
        'execution_enabled', 'sdk_paused', 'protocol',
    )

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.core = FusionState(clock)
        self.adapter = None
        self.adapter_received = None
        self.controller = None
        self.controller_received = None
        self.renderer = None
        self.renderer_received = None
        self.lio_stamp_ns = 0
        self.sequence = 0
        self.last_snapshot_id = None

    def update_adapter(self, value):
        value = _object(value)
        if value is None or not isinstance(value.get('map_session_id'), str) or not value['map_session_id']:
            return False
        session = value['map_session_id']
        if self.adapter is None or session != self.adapter['map_session_id']:
            # An upstream session replacement invalidates old frame geometry.
            # No navigation state is changed or sent back to the queue.
            self.core = FusionState(self.clock)
            self.core.session_id = session
            self.renderer = None
            self.renderer_received = None
            self.controller = None
            self.controller_received = None
            self.lio_stamp_ns = 0
            self.last_snapshot_id = None
        self.adapter = value
        self.adapter_received = self.clock()
        return True

    def update_bridge(self, value):
        value = _object(value)
        if value is None:
            return False
        # FusionState.update_bridge also cancels its legacy queue. Do not use
        # that path: these flags are observations, not a second controller.
        self.core.bridge = value
        self.core.bridge_received = self.clock()
        return True

    def update_controller(self, value):
        value = _object(value)
        if value is None:
            return False
        self.controller = value
        self.controller_received = self.clock()
        return True

    def update_renderer(self, value):
        value = _object(value)
        if value is None:
            return False
        self.renderer = value
        self.renderer_received = self.clock()
        return True

    def update_pose(self, x, y, yaw, source_stamp):
        # The queue's session is authoritative. A backwards observation is
        # ignored until the queue reports its new coordinate session.
        if source_stamp < self.core.pose_stamp_ns:
            return False
        return self.core.update_pose(x, y, yaw, source_stamp)

    def update_grid(self, width, height, resolution, ox, oy, data, source_stamp):
        # Grid resolution changes are observations too; do not manufacture a
        # second session ID in FusionState.update_grid.
        old_resolution = self.core.resolution
        self.core.resolution = None
        accepted = self.core.update_grid(width, height, resolution, ox, oy, data, source_stamp)
        if not accepted:
            self.core.resolution = old_resolution
        return accepted

    def update_lio(self, valid, source_stamp, now_ns):
        if source_stamp <= self.lio_stamp_ns or source_stamp <= 0:
            return False
        self.lio_stamp_ns = source_stamp
        # Diagnostic only; the upstream tracker keeps its own input checks.
        self.core.update_lio(bool(valid) and -.05 <= (now_ns-source_stamp)/1e9 <= 2)
        return True

    def update_path(self, points):
        if not all(math.isfinite(v) and abs(v) <= 1e6 for p in points for v in p):
            return False
        self.core.planned_path = list(points)
        return True

    def _age(self, received):
        return None if received is None else max(0.0, self.clock()-received)

    def state(self, now_ns):
        state = self.core.state(now_ns)
        if self.adapter is None:
            state.update(ready=False, status='waiting_for_adapter', reason='queue_state_not_received')
        else:
            # Whitelist execution fields: upstream JSON must not replace
            # measured pose, sensor stamps or source ages.
            state.update({key: copy.deepcopy(self.adapter[key]) for key in self.EXECUTION_FIELDS
                          if key in self.adapter})
            state.setdefault('operator_paused', False)
            if 'ready' not in self.adapter:
                state['ready'] = not any(self.adapter.get(key, False) for key in
                                         ('manual_latched', 'remote_active', 'operator_paused', 'sdk_paused'))
        state['execution_owner'] = 'radar'
        ages = state['observation_ages']
        ages.update(adapter_received_s=self._age(self.adapter_received),
                    controller_received_s=self._age(self.controller_received),
                    renderer_received_s=self._age(self.renderer_received),
                    lio_source_s=(now_ns-self.lio_stamp_ns)/1e9 if self.lio_stamp_ns else None)
        if self.controller is not None:
            state['controller'] = copy.deepcopy(self.controller)
        active = state.get('pending_goal') or state.get('active_goal')
        pose = state.get('pose')
        if isinstance(active, dict) and pose is not None:
            x, y = active.get('x'), active.get('y')
            if all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in (x, y)):
                state['distances']['goal_straight_line_m'] = math.hypot(x-pose['x'], y-pose['y'])
        if not active:
            state['distances']['active_path_total_m'] = 0.0
            state['distances']['active_path_remaining_m'] = None
        else:
            progress = active.get('progress')
            if isinstance(progress, (int, float)) and not isinstance(progress, bool) and math.isfinite(progress):
                state['distances']['active_path_remaining_m'] = max(
                    0.0, state['distances']['active_path_total_m']-progress)
        if self.last_snapshot_id:
            state['snapshot_id'] = self.last_snapshot_id
        return state

    def snapshot(self, now_ns):
        state = self.state(now_ns)
        self.sequence += 1
        self.last_snapshot_id = state['map_session_id']+':'+str(self.sequence)
        state.update(snapshot_id=self.last_snapshot_id, snapshot_published_stamp_ns=now_ns,
                     rendered_stamp_ns=0, images={}, views={})
        rendered = self.renderer
        current = (isinstance(rendered, dict) and rendered.get('session_id') == state['map_session_id']
                   and isinstance(rendered.get('images'), dict))
        for view in ('overview', 'local'):
            if (current and isinstance(rendered['images'].get(view), str) and rendered['images'][view]
                    and isinstance(rendered.get(view), dict)):
                state['images'][view] = rendered['images'][view]
                state['views'][view] = copy.deepcopy(rendered[view])
            else:
                reason = (rendered or {}).get(view+'_error') if isinstance(rendered, dict) else None
                state.setdefault('render_errors', {})[view] = reason or (
                    'renderer_session_mismatch' if isinstance(rendered, dict) else 'renderer_unavailable')
        if current:
            state['renderer'] = {name: rendered.get(name) for name in ('sequence', 'rendered_stamp_ns', 'render_ms')}
            # An old image is not a post-submit capture just because this
            # observer publishes again; archive pairing uses the true draw time.
            draw_stamp = rendered.get('rendered_stamp_ns')
            if isinstance(draw_stamp, int) and not isinstance(draw_stamp, bool) and draw_stamp > 0:
                state['rendered_stamp_ns'] = draw_stamp
        return state


def create_observer_node():
    """Import ROS only at the boundary so aggregation can be tested offline."""
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry, OccupancyGrid, Path
    from sensor_msgs.msg import PointCloud2
    from sdf_interfaces.msg import SdfMap
    from point_lio_enhance.msg import LioInfo

    class QueueObserver(Node):
        def __init__(self):
            super().__init__('g1_navigation_manager')
            self.lock = threading.RLock()
            self.observations = QueueObservationState()
            self.declare_parameter('snapshot_hz', 1.0)
            self.declare_parameter('map_frame', 'map')
            self.declare_parameter('base_frame', 'g1_base_link')
            hz = float(self.get_parameter('snapshot_hz').value)
            if not math.isfinite(hz) or hz <= 0:
                raise ValueError('snapshot_hz must be finite and positive')
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.state_pub = self.create_publisher(String, '/g1/navigation/state', latched)
            self.snapshot_pub = self.create_publisher(String, '/g1/navigation/snapshot', latched)
            self.create_subscription(String, '/g1/navigation/adapter_state',
                                     lambda msg: self._json(msg, 'update_adapter'), latched)
            self.create_subscription(String, '/g1/controller/status',
                                     lambda msg: self._json(msg, 'update_controller'), 10)
            self.create_subscription(String, '/g1/navigation/bridge_state',
                                     lambda msg: self._json(msg, 'update_bridge'), 10)
            self.create_subscription(String, '/g1/navigation/map/views',
                                     lambda msg: self._json(msg, 'update_renderer'), latched)
            self.create_subscription(Odometry, '/Odometry_to_base_link', self._odom, qos_profile_sensor_data)
            self.create_subscription(OccupancyGrid, '/g1/navigation/local_grid', self._grid, qos_profile_sensor_data)
            self.create_subscription(PointCloud2, '/static_history_obstacles', self._history, latched)
            self.create_subscription(SdfMap, '/sdf_map', self._planning_map, latched)
            self.create_subscription(LioInfo, '/point_lio_enhance/lio_info', self._lio, qos_profile_sensor_data)
            self.create_subscription(Path, '/g1/controller/reference_path', self._path, latched)
            self.create_timer(.05, self._state)
            self.create_timer(1.0/hz, self._snapshot)

        def _json(self, msg, method):
            try:
                value = json.loads(msg.data)
                with self.lock:
                    accepted = getattr(self.observations, method)(value)
                if not accepted:
                    raise ValueError('invalid object')
            except (ValueError, TypeError):
                self.get_logger().warning('Invalid read-only navigation observation: '+method)

        def _map_frame(self, msg):
            return msg.header.frame_id == self.get_parameter('map_frame').value

        def _odom(self, msg):
            if not self._map_frame(msg) or msg.child_frame_id != self.get_parameter('base_frame').value:
                return
            q = msg.pose.pose.orientation
            if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > .05:
                return
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            with self.lock:
                self.observations.update_pose(msg.pose.pose.position.x, msg.pose.pose.position.y,
                                              yaw, stamp_ns(msg.header.stamp))

        def _grid(self, msg):
            if not self._map_frame(msg):
                return
            q = msg.info.origin.orientation
            if (not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)) or
                    abs(q.x)+abs(q.y)+abs(q.z) > 1e-8 or abs(abs(q.w)-1) > 1e-8):
                return
            with self.lock:
                self.observations.update_grid(msg.info.width, msg.info.height, msg.info.resolution,
                    msg.info.origin.position.x, msg.info.origin.position.y, msg.data, stamp_ns(msg.header.stamp))

        def _history(self, msg):
            if not self._map_frame(msg) or msg.header.stamp.sec < 0 or not 0 <= msg.header.stamp.nanosec < 1000000000:
                return
            source_stamp = stamp_ns(msg.header.stamp)
            if source_stamp > self.get_clock().now().nanoseconds+50000000:
                return
            try:
                count = history_count(msg)
            except (ValueError, TypeError, AttributeError):
                self.get_logger().warning('Invalid upstream history projection')
                return
            with self.lock:
                self.observations.core.update_history(count, source_stamp)

        def _planning_map(self, msg):
            if self._map_frame(msg):
                with self.lock:
                    self.observations.core.update_planning_bounds(msg.map_size.x, msg.map_size.y,
                        msg.scale, msg.origin.x, msg.origin.y, stamp_ns(msg.header.stamp))

        def _lio(self, msg):
            with self.lock:
                self.observations.update_lio(msg.tracking_valid, stamp_ns(msg.header.stamp),
                                             self.get_clock().now().nanoseconds)

        def _path(self, msg):
            if self._map_frame(msg):
                with self.lock:
                    self.observations.update_path([(p.pose.position.x, p.pose.position.y) for p in msg.poses])

        def _state(self):
            with self.lock:
                state = self.observations.state(self.get_clock().now().nanoseconds)
            self.state_pub.publish(String(data=encoded(state)))

        def _snapshot(self):
            with self.lock:
                state = self.observations.snapshot(self.get_clock().now().nanoseconds)
            self.snapshot_pub.publish(String(data=encoded(state)))

    return QueueObserver()


def main(args=None):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    rclpy.init(args=args)
    node = create_observer_node()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # Observation shutdown must not send commands to the upstream queue.
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
