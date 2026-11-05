"""Deterministic fusion state. No ROS, network, files, or motor output."""
import copy
import math
import time
import uuid
from .waypoint_queue import WaypointQueue


TERMINAL = {'reached', 'failed', 'cancelled', 'superseded'}
MAX_COORDINATE = 1e6  # Numerical guard, not a traversability or task policy.


class FusionState:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.bridge = {}
        self.bridge_received = -math.inf
        self.epoch = 0
        self.generation = 0
        self.records = {}
        self.cancelled_ids = {}
        self.active_id = None
        self.pending_id = None
        self.owner_id = None
        self.waypoint_queue = WaypointQueue()
        self.queue_requests = {}
        self.queue_dispatches = []
        self.reset('startup')

    def reset(self, reason):
        for record in self.records.values():
            if record['status'] not in TERMINAL:
                record.update(status='cancelled', reason=reason)
        self.session_id = uuid.uuid4().hex
        self.generation += 1
        self.active_id = self.pending_id = None
        self.waypoint_queue.clear()
        self.queue_dispatches = []
        self.discard_path_generation = None
        # Actual coordinate resets clear the current task; session labels are
        # diagnostic metadata and are not an admission permit.
        self.owner_id = None
        self.latest_goal_id = None
        self.pose = self.start = None
        self.pose_stamp_ns = self.observation_stamp_ns = 0
        self.pose_received = self.grid_received = self.lio_received = -math.inf
        self.tracking_valid = False
        # Grid cells, the ESDF display map and the history XY points are drawn by the
        # C++ fusion_map_renderer. Only freshness and counts are tracked here.
        self.resolution = None
        self.history_count = 0
        self.history_stamp_ns = 0
        self.history_received = -math.inf
        self.planning_bounds = None
        self.planning_map_stamp_ns = 0
        self.planning_resolution = None
        # The travelled path itself lives in fusion_map_renderer; only its length
        # and sample count are state of the navigation session.
        self.path_samples = 0
        self.last_xy = None
        self.path_length = 0.0
        self.planned_path = []
        self.reason = reason
        self.last_control_signature = None

    def update_bridge(self, state):
        if not isinstance(state, dict):
            return
        old_manual = bool(self.bridge.get('manual_latched') or self.bridge.get('remote_active'))
        self.bridge = dict(state)
        self.bridge_received = self.clock()
        self.epoch = int(state.get('control_epoch', 0))
        manual = bool(state.get('manual_latched') or state.get('remote_active'))
        if manual and not old_manual:
            self.invalidate(state.get('reason') or 'manual_takeover')

    def update_pose(self, x, y, yaw, stamp_ns):
        if not all(math.isfinite(v) and abs(v) <= MAX_COORDINATE for v in (x, y, yaw)) or stamp_ns <= 0:
            return False
        if self.pose_stamp_ns and stamp_ns < self.pose_stamp_ns:
            self.reset('odometry_clock_reset')
        if stamp_ns <= self.pose_stamp_ns:
            return False
        self.pose = {'x': x, 'y': y, 'yaw': yaw}
        if self.start is None:
            self.start = dict(self.pose)
        if self.last_xy is not None:
            self.path_length += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)
        self.path_samples += 1
        self.pose_stamp_ns = stamp_ns
        self.pose_received = self.clock()
        return True

    def update_grid(self, width, height, resolution, ox, oy, data, stamp_ns):
        """Validate the native observation grid and record its freshness.

        Only the header and the data length are used: the cells are rendered by
        fusion_map_renderer, so the manager never walks them. A changed
        resolution starts a new map session.
        """
        if (stamp_ns <= self.observation_stamp_ns or stamp_ns <= 0 or
                width <= 0 or height <= 0 or width * height != len(data) or
                not all(math.isfinite(v) and abs(v) <= MAX_COORDINATE for v in (resolution, ox, oy)) or resolution <= 0):
            return False
        if self.resolution is not None and abs(self.resolution - resolution) > 1e-9:
            self.reset('grid_resolution_changed')
        self.resolution = resolution
        self.observation_stamp_ns = stamp_ns
        self.grid_received = self.clock()
        return True

    def update_history(self, count, stamp_ns):
        """Record the upstream active-window projection size and freshness.

        Empty snapshots are valid, as are equal source stamps: map_bridge can move
        its window without another sensor frame. Receipt time never changes source
        age. Point decoding and coordinate checks belong to fusion_map_renderer.
        """
        if (not isinstance(stamp_ns, int) or isinstance(stamp_ns, bool) or
                not isinstance(count, int) or isinstance(count, bool) or
                (stamp_ns < self.history_stamp_ns and (stamp_ns != 0 or count)) or stamp_ns < 0 or
                not 0 <= count <= 1000000 or (count and stamp_ns == 0)):
            return False
        self.history_count = count
        self.history_stamp_ns = stamp_ns
        self.history_received = self.clock()
        return True

    def update_planning_bounds(self, width, height, resolution, ox, oy, stamp_ns):
        """Read geometry only; SDF clearance never proves observed free space."""
        if (not isinstance(width, int) or not isinstance(height, int) or
                isinstance(width, bool) or isinstance(height, bool) or
                width <= 0 or height <= 0 or width * height > 36000000 or
                not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                        and math.isfinite(v) and abs(v) <= MAX_COORDINATE
                        for v in (resolution, ox, oy)) or resolution <= 0 or
                stamp_ns <= 0 or stamp_ns < self.planning_map_stamp_ns):
            return False
        self.planning_bounds = dict(xmin=ox, xmax=ox+width*resolution,
                                    ymin=oy, ymax=oy+height*resolution)
        self.planning_map_stamp_ns = stamp_ns
        self.planning_resolution = resolution
        return True

    def update_lio(self, valid):
        self.tracking_valid = bool(valid)
        self.lio_received = self.clock()

    def health(self, ros_now_ns=None):
        now = self.clock()
        return {
            'bridge': now - self.bridge_received <= .25 and bool(self.bridge.get('ready')),
            'odometry': now - self.pose_received <= .5 and self.pose is not None and
                        (ros_now_ns is None or -.05 <= (ros_now_ns - self.pose_stamp_ns) / 1e9 <= .5),
            'map': now - self.grid_received <= 2.0 and self.observation_stamp_ns > 0 and
                   (ros_now_ns is None or -.05 <= (ros_now_ns - self.observation_stamp_ns) / 1e9 <= 2),
            'lio': now - self.lio_received <= 2.0 and self.tracking_valid,
        }

    def ready(self, ros_now_ns=None):
        return (not self.bridge.get('manual_latched', False) and
                not self.bridge.get('remote_active', False))

    def execution_authorized(self):
        """Explicit handheld intervention only; stream health is diagnostic."""
        return (not self.bridge.get('manual_latched', False)
                and not self.bridge.get('remote_active', False))

    def observation_ages(self, ros_now_ns=None):
        now = self.clock()
        def age(received):
            return max(0.0, now-received) if math.isfinite(received) else None
        return {'bridge_received_s': age(self.bridge_received),
                'odometry_received_s': age(self.pose_received),
                'grid_received_s': age(self.grid_received),
                'lio_received_s': age(self.lio_received),
                'history_received_s': age(self.history_received),
                'history_source_s': ((ros_now_ns-self.history_stamp_ns)/1e9
                    if ros_now_ns is not None and self.history_stamp_ns else None),
                'odometry_source_s': ((ros_now_ns-self.pose_stamp_ns)/1e9
                    if ros_now_ns is not None and self.pose_stamp_ns else None),
                'grid_source_s': ((ros_now_ns-self.observation_stamp_ns)/1e9
                    if ros_now_ns is not None and self.observation_stamp_ns else None)}

    def invalidate(self, reason):
        changed = False
        for record in self.records.values():
            if record['status'] not in TERMINAL:
                record.update(status='cancelled', reason=reason)
                changed = True
        if changed or self.active_id or self.pending_id:
            self.generation += 1
        self.active_id = self.pending_id = None
        self.waypoint_queue.clear()
        self.queue_dispatches = []
        self.discard_path_generation = None
        # Keep terminal receipts while clearing the current task label.
        self.owner_id = None
        self.planned_path = []
        self.reason = reason

    def submit(self, request, ros_now_ns=None):
        request = dict(request)
        request.setdefault('owner_id', '')
        request.setdefault('map_session_id', self.session_id)
        request.setdefault('control_epoch', self.epoch)
        goal_id = request.get('goal_id', '')
        if goal_id in self.queue_requests:
            return {'accepted': False, 'ok': False, 'error': 'goal_id_conflict', 'goal_id': goal_id}
        previous = self.records.get(goal_id)
        if previous:
            keys = ('x', 'y', 'has_yaw', 'yaw')
            if all(previous.get(k) == request.get(k) for k in keys):
                return dict(previous, accepted=previous['status'] not in {'cancelled', 'failed', 'superseded'})
            return {'accepted': False, 'ok': False, 'error': 'goal_id_conflict', 'goal_id': goal_id}
        error = None
        if not goal_id:
            error = 'missing_goal_identity'
        elif goal_id in self.cancelled_ids:
            error = 'cancelled_before_acceptance'
        elif not self.ready(ros_now_ns):
            error = ((self.bridge.get('reason') or 'manual_takeover') if
                     self.bridge.get('manual_latched') or self.bridge.get('remote_active') else
                     'navigation_not_ready')
        elif not all(isinstance(request.get(k), (int, float)) and not isinstance(request[k], bool)
                     and math.isfinite(request[k]) and abs(request[k]) <= MAX_COORDINATE for k in ('x', 'y', 'yaw')):
            error = 'invalid_goal_coordinates'
        if error:
            return {'accepted': False, 'ok': False, 'error': error, 'goal_id': goal_id}
        # Legacy single-target tools replace all queued work, through the same
        # coordinate/manual checks as queued targets.
        replacing_queue = bool(self.waypoint_queue.points()) and not self.waypoint_queue.completed
        self.waypoint_queue.clear()
        self.queue_dispatches = []
        replaced = self.pending_id or self.active_id
        for old in self.records.values():
            if old['status'] not in TERMINAL:
                old.update(status='superseded', reason='new_target')
        self.generation += 1
        # A normal single-to-single update may join its current path while a
        # replacement is planned. Cleared queue stages must stop immediately.
        self.discard_path_generation = self.generation if replacing_queue else None
        if replacing_queue:
            self.active_id = None
            self.planned_path = []
        self.owner_id = request['owner_id']
        record = dict(request, accepted=True, ok=True, status='accepted', generation=self.generation,
                      replaces_goal_id=replaced, accepted_stamp_ns=ros_now_ns,
                      updated_monotonic=self.clock(), accepted_monotonic=self.clock())
        self.records[goal_id] = record
        self.latest_goal_id = goal_id
        self.pending_id = goal_id
        self.reason = 'accepted'
        return dict(record)

    def _queue_admission_error(self, request, ros_now_ns):
        request_id = request.get('request_id', '')
        if not request_id or len(request_id) > 256:
            return 'missing_goal_identity'
        if request_id in self.cancelled_ids:
            return 'cancelled_before_acceptance'
        if not self.ready(ros_now_ns):
            return ((self.bridge.get('reason') or 'manual_takeover') if
                    self.bridge.get('manual_latched') or self.bridge.get('remote_active') else 'navigation_not_ready')
        return None

    def manage_queue(self, request, ros_now_ns=None):
        """Atomically edit the shared ordered navigation queue."""
        request = copy.deepcopy(request)
        request.setdefault('owner_id', '')
        if request.get('operation') == WaypointQueue.SET_FINAL:
            request.setdefault('clear_intermediates', True)
        else:
            # This service field only affects destination replacement.
            request.pop('clear_intermediates', None)
        request_id = request.get('request_id', '')
        previous = self.queue_requests.get(request_id)
        if previous:
            business = lambda value: {key: item for key, item in value.items()
                                      if key not in {'owner_id', 'map_session_id', 'control_epoch'}}
            if business(previous['request']) != business(request):
                return {'ok': False, 'accepted': False, 'error': 'request_id_conflict', 'goal_id': request_id}
            return self.query(request_id)
        error = self._queue_admission_error(request, ros_now_ns)
        if not error and request_id in self.records:
            error = 'request_id_conflict'
        operation = request.get('operation')
        point_operation = operation in (WaypointQueue.ADD_INTERMEDIATE, WaypointQueue.SET_FINAL,
                                        WaypointQueue.APPEND_FINAL)
        if not error and operation == WaypointQueue.SET_FINAL and not isinstance(request['clear_intermediates'], bool):
            error = 'invalid_clear_intermediates'
        if not error and point_operation:
            waypoint_id = request.get('waypoint_id', '')
            if not isinstance(waypoint_id, str) or not waypoint_id or len(waypoint_id) > 128:
                error = 'invalid_waypoint_id'
            elif not isinstance(request.get('has_yaw'), bool) or not all(
                    isinstance(request.get(key), (int, float)) and not isinstance(request[key], bool)
                    and math.isfinite(request[key]) and abs(request[key]) <= MAX_COORDINATE
                    for key in ('x', 'y', 'yaw')):
                error = 'invalid_goal_coordinates'
        if error:
            return {'ok': False, 'accepted': False, 'error': error, 'goal_id': request_id}
        candidate = copy.deepcopy(self.waypoint_queue)
        if candidate.completed:
            # A completed receipt is final; new points start new queued work.
            candidate.clear()
        # A live legacy single target is its own independent final. Adding an
        # intermediate can wrap that target without losing its query identity.
        current_id = self.pending_id or self.active_id
        adopted = None
        if not candidate.points() and current_id:
            adopted = self.records[current_id]
            candidate.final = {key: adopted[key] for key in ('goal_id', 'x', 'y', 'has_yaw', 'yaw')}
            candidate.final['waypoint_id'] = adopted.get('waypoint_id', current_id)
        point = None
        if point_operation:
            point = {key: request[key] for key in ('waypoint_id', 'x', 'y', 'has_yaw', 'yaw')}
            point['goal_id'] = request_id
        error = candidate.apply(operation, point, request.get('before_id', ''), request.get('ids', []),
                                request.get('clear_intermediates', True))
        if error:
            return {'ok': False, 'accepted': False, 'error': error, 'goal_id': request_id}
        if adopted:
            adopted.update(queue_managed=True, waypoint_id=candidate.final['waypoint_id'] if
                           candidate.final and candidate.final['goal_id'] == current_id else
                           adopted.get('waypoint_id', current_id))
        old_points = {item['goal_id'] for item in self.waypoint_queue.points()}
        if current_id:
            old_points.add(current_id)
        remaining = {item['goal_id'] for item in candidate.points()}
        for goal_id in old_points - remaining:
            record = self.records.get(goal_id)
            if record and record['status'] not in TERMINAL:
                record.update(status='superseded' if operation == WaypointQueue.SET_FINAL else 'cancelled',
                              reason='final_replaced' if operation == WaypointQueue.SET_FINAL else 'waypoint_removed')
        if point_operation:
            self.records[request_id] = dict(point, owner_id=request['owner_id'],
                map_session_id=self.session_id, control_epoch=self.epoch, queue_managed=True,
                request_id=request_id, operation=operation,
                accepted=True, ok=True, status='queued', generation=None, reason=request.get('reason', ''),
                accepted_stamp_ns=ros_now_ns, updated_monotonic=self.clock(), accepted_monotonic=self.clock())
            self.latest_goal_id = request_id
            if operation == WaypointQueue.SET_FINAL:
                self.records[request_id]['clear_intermediates'] = request['clear_intermediates']
        self.waypoint_queue = candidate
        self.owner_id = request['owner_id'] if candidate.points() else None
        self._sync_queue(ros_now_ns)
        result = (dict(self.records[request_id]) if point_operation else
                  {'ok': True, 'accepted': True, 'goal_id': request_id, 'status': 'applied'})
        result.update(request_id=request_id, operation=operation,
                      waypoint_queue=self.waypoint_queue.snapshot(self.records))
        self.queue_requests[request_id] = {'request': copy.deepcopy(request), 'result': copy.deepcopy(result)}
        self.reason = 'queue_updated'
        return result

    def _sync_queue(self, ros_now_ns=None):
        """Dispatch just the new active item using the existing fusion goal ID."""
        point = self.waypoint_queue.active()
        desired = point['goal_id'] if point else None
        current = self.pending_id or self.active_id
        if current == desired and (desired is None or self.records[desired]['status'] != 'queued'):
            return
        if current:
            record = self.records[current]
            if current in {item['goal_id'] for item in self.waypoint_queue.points()}:
                record.update(status='queued', reason='waypoint_preempted')
        self.generation += 1
        self.active_id = self.pending_id = None
        self.discard_path_generation = self.generation
        self.planned_path = []
        self.queue_dispatches = []
        if desired is None:
            return
        record = self.records[desired]
        record.update(status='accepted', generation=self.generation, progress=0,
                      replaces_goal_id=current, accepted_stamp_ns=ros_now_ns,
                      accepted_monotonic=self.clock(), updated_monotonic=self.clock())
        record.pop('actual_endpoint', None)
        self.pending_id = desired
        self.latest_goal_id = desired
        self.queue_dispatches.append(dict(record))

    def take_queue_dispatches(self):
        records, self.queue_dispatches = self.queue_dispatches, []
        return records

    def query(self, goal_id):
        record = self.records.get(goal_id)
        if record:
            result = dict(record, found=True, accepted=record['status'] not in {'failed', 'cancelled', 'superseded'})
        elif goal_id in self.queue_requests:
            result = dict(self.queue_requests[goal_id]['result'], found=True)
        else:
            result = {'ok': False, 'found': False, 'error': 'unknown_goal', 'goal_id': goal_id}
            if goal_id in self.cancelled_ids:
                result.update(found=True, accepted=False, status='cancelled', error='cancelled_before_acceptance')
        if record and record.get('queue_managed') or goal_id in self.queue_requests:
            result['waypoint_queue'] = self.waypoint_queue.snapshot(self.records)
        return result

    def event(self, event):
        record = self.records.get(event.get('goal_id'))
        if not record or record['status'] in TERMINAL:
            return False
        if record['goal_id'] not in {self.pending_id, self.active_id}:
            return False
        state = event.get('state')
        if state not in {'planning', 'planned', 'tracking', 'reached', 'failed'}:
            return False
        if not math.isfinite(event.get('progress', 0)):
            return False
        if event.get('has_endpoint') and not all(math.isfinite(event.get(k, math.nan)) and
                abs(event[k]) <= MAX_COORDINATE for k in ('endpoint_x', 'endpoint_y')):
            return False
        order = {'accepted': 0, 'planning': 1, 'planned': 2, 'tracking': 3}
        if state in order and order.get(record['status'], -1) > order[state]:
            # A retry/observation wait is still a live receipt for this identity.
            # Keep the execution phase monotonic, but do not time out an executor
            # which is actively retaining and replanning the accepted goal.
            record['updated_monotonic'] = self.clock()
            return False
        record.update(status=state, reason=event.get('reason', ''), progress=event.get('progress', 0))
        record['updated_monotonic'] = self.clock()
        if event.get('has_endpoint'):
            record['actual_endpoint'] = {'x': event['endpoint_x'], 'y': event['endpoint_y']}
        if state == 'tracking':
            self.active_id, self.pending_id = record['goal_id'], None
        elif state in {'failed', 'reached'}:
            self.active_id = self.pending_id = None
            # Clear the reporting label once this single target completes.
            if self.owner_id == record.get('owner_id') and not record.get('queue_managed'):
                self.owner_id = None
            if state == 'failed':
                self.generation += 1
                self.planned_path = []
            if record.get('queue_managed'):
                if state == 'reached':
                    self.waypoint_queue.reached(record['goal_id'])
                    self._sync_queue()
                    if self.waypoint_queue.completed:
                        self.owner_id = None
                else:
                    self.invalidate('queue_execution_failed')
        return True

    def cancel(self, owner_id, goal_id, reason):
        if owner_id is None:
            return False
        if goal_id:
            if goal_id in self.records and self.records[goal_id]['owner_id'] != owner_id:
                return False
            self.cancelled_ids[goal_id] = owner_id
        records = [r for r in self.records.values() if r['owner_id'] == owner_id and
                   (not goal_id or r['goal_id'] == goal_id) and r['status'] not in TERMINAL]
        cancelled = {record['goal_id'] for record in records}
        for record in records:
            record.update(status='cancelled', reason=reason)
            self.cancelled_ids[record['goal_id']] = owner_id
        queue_changed = bool(cancelled & {point['goal_id'] for point in self.waypoint_queue.points()})
        if queue_changed:
            self.waypoint_queue.intermediates = [point for point in self.waypoint_queue.intermediates
                                                if point['goal_id'] not in cancelled]
            if self.waypoint_queue.final and self.waypoint_queue.final['goal_id'] in cancelled:
                self.waypoint_queue.final = None
            self.waypoint_queue.completed = False
            self.waypoint_queue.revision += 1
            self._sync_queue()
        elif cancelled & {self.active_id, self.pending_id}:
            self.generation += 1
            self.active_id = self.pending_id = None
            self.planned_path = []
            self.queue_dispatches = []
        current = self.records.get(self.pending_id or self.active_id)
        self.owner_id = current.get('owner_id') if current else None
        return bool(records)

    def expire_pending(self, ack_timeout=3.0, planning_timeout=30.0):
        record = self.records.get(self.pending_id)
        if not record:
            return False
        timeout = ack_timeout if record['status'] in {'accepted', 'planned'} else planning_timeout
        if self.clock() - record.get('updated_monotonic', self.clock()) <= timeout:
            return False
        return self.event(dict(record, state='failed', reason='navigation_ack_timeout' if
                         record['status'] in {'accepted', 'planned'} else 'planning_timeout'))

    def state(self, ros_now_ns=None):
        ready = self.ready(ros_now_ns)
        active = self.records.get(self.active_id)
        pending = self.records.get(self.pending_id)
        target = pending or active
        distance = None
        if target and self.pose:
            distance = math.hypot(target['x'] - self.pose['x'], target['y'] - self.pose['y'])
        path_total = sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(self.planned_path, self.planned_path[1:]))
        path_remaining = max(0, path_total-active.get('progress', 0)) if active else None
        manual = bool(self.bridge.get('manual_latched') or self.bridge.get('remote_active'))
        return {'ok': True, 'map_session_id': self.session_id, 'control_epoch': self.epoch,
                'generation': self.generation, 'ready': ready,
                'owner_id': self.owner_id,
                'waypoint_queue': self.waypoint_queue.snapshot(self.records),
                'manual_latched': bool(self.bridge.get('manual_latched', False)),
                'remote_active': bool(self.bridge.get('remote_active', False)),
                'remote_fresh': bool(self.bridge.get('remote_fresh', False)),
                'sdk_status_fresh': bool(self.bridge.get('sdk_status_fresh', False)),
                'bridge_reason': self.bridge.get('reason', ''),
                'status': 'manual' if manual else
                          (target['status'] if target else ('idle' if ready else 'not_ready')),
                'reason': (self.bridge.get('reason') or 'manual_takeover') if manual else self.reason,
                'frame_id': 'map', 'units': 'm',
                'pose': self.pose, 'start': self.start, 'active_goal': active, 'pending_goal': pending,
                'last_goal': self.records.get(self.latest_goal_id),
                'pose_stamp_ns': self.pose_stamp_ns, 'observation_stamp_ns': self.observation_stamp_ns,
                'planning_bounds_m': self.planning_bounds,
                'history': {'source': '/static_history_obstacles',
                            'semantics': 'upstream_xyz_active_window_snapshot',
                            'stamp_ns': self.history_stamp_ns,
                            'active_columns': self.history_count},
                'health': self.health(ros_now_ns), 'trajectory_samples': self.path_samples,
                'observation_ages': self.observation_ages(ros_now_ns),
                'execution_owner': 'radar',
                'distances': {'travelled_m': self.path_length, 'goal_straight_line_m': distance,
                              'active_path_total_m': path_total, 'active_path_remaining_m': path_remaining}}
