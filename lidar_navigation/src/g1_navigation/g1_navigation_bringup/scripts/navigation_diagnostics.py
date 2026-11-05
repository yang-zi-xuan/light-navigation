#!/usr/bin/env python3
"""Passively retain bounded, low-rate navigation evidence; never publish commands."""
import json
from collections import deque
from logging.handlers import RotatingFileHandler
import math
import os
from pathlib import Path
import shutil
import time


def stamp_ns(stamp):
    return int(stamp.sec) * 1000000000 + int(stamp.nanosec)


def finite_json(value):
    """Keep missing/invalid numerical evidence JSON-compatible without hiding it as zero."""
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, bytes):
        # Foxy represents IDL byte fields such as DiagnosticStatus.level as bytes.
        return int.from_bytes(value, 'little') if len(value) == 1 else value.hex()
    if isinstance(value, dict):
        return {str(k): finite_json(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [finite_json(v) for v in value]
    return value


def navigation_summary(data):
    # Explicit selection excludes rendered images, trajectory arrays and arbitrary payloads.
    keys = ('map_session_id', 'control_epoch', 'generation', 'ready', 'status', 'reason',
            'pose', 'pose_stamp_ns', 'observation_stamp_ns', 'planning_bounds_m', 'health',
            'observation_ages', 'operator_paused', 'manual_latched', 'remote_active',
            'execution_enabled', 'observer_source_counts')
    result = {k: data[k] for k in keys if k in data}
    for k in ('active_goal', 'pending_goal', 'last_goal'):
        goal = data.get(k)
        result[k] = ({key: goal[key] for key in
                     ('x', 'y', 'yaw', 'has_yaw', 'goal_id', 'status', 'generation',
                      'reason', 'actual_endpoint') if key in goal}
                    if isinstance(goal, dict) else None)
    return result


def diagnostic_entries(msg, entry_name):
    entries = []
    for entry in msg.status:
        if entry.name == entry_name:
            entries.append(dict(name=entry.name, level=entry.level,
                                message=entry.message[:512],
                                values={v.key[:80]: v.value[:160] for v in entry.values[:80]}))
            if len(entries) == 4:
                break
    return entries


class TrackingTransitions:
    """Retain short suspect/recovery transitions between the 1 Hz disk snapshots."""
    def __init__(self):
        self.events = deque(maxlen=8)
        self.last_signature = None

    def observe(self, source_stamp_ns, entries):
        for entry in entries:
            values = entry['values']
            signature = (values.get('state'), values.get('reason', entry['message']))
            if signature != self.last_signature:
                self.last_signature = signature
                keys = ('state', 'reason', 'max_speed_m_s', 'body_speed_m_s',
                        'displacement_speed_m_s', 'recovery_count', 'seed_stamp_s',
                        'seed_position_world_xyz', 'last_healthy_stamp_s',
                        'recovery_trigger_persistence_s', 'lidar_valid_points',
                        'lidar_update_batches')
                self.events.append(dict(source_stamp_ns=source_stamp_ns,
                                        values={k: values[k] for k in keys if k in values}))
        return list(self.events)


class BoundedJournal:
    def __init__(self, directory, file_bytes, file_count, min_free_bytes):
        self.directory = Path(directory).expanduser().resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.min_free_bytes = min_free_bytes
        self.file_bytes = file_bytes
        self.handler = RotatingFileHandler(str(self.directory / 'navigation.jsonl'),
                                          maxBytes=file_bytes, backupCount=file_count - 1,
                                          encoding='utf-8', delay=True)
        # Log I/O failures are handled here, outside the navigation/control nodes.

    def write(self, row):
        if shutil.disk_usage(self.directory).free < self.min_free_bytes:
            return 'low_disk_space'
        line = json.dumps(finite_json(row), ensure_ascii=False, separators=(',', ':'),
                          allow_nan=False)
        if len(line.encode('utf-8')) + 1 > min(self.file_bytes, 65536):
            return 'record_too_large'
        # Call the file operations directly so an OSError is reported to the caller.
        # The standard handler counts characters; enforce the configured byte cap for UTF-8.
        current_size = self.handler.baseFilename
        if Path(current_size).exists() and Path(current_size).stat().st_size + len(line.encode('utf-8')) + 1 >= self.file_bytes:
            self.handler.doRollover()
        if self.handler.stream is None:
            self.handler.stream = self.handler._open()
        self.handler.stream.write(line + '\n')
        self.handler.flush()
        return 'written'

    def close(self):
        self.handler.close()


class SnapshotSchedule:
    def __init__(self, active_period, idle_period):
        self.active_period, self.idle_period = active_period, idle_period
        self.next_write = None
        self.last_active = None

    def due(self, now, active):
        changed = active != self.last_active
        period = self.active_period if active else self.idle_period
        if changed or self.next_write is None:
            self.next_write, self.last_active = now + period, active
            return True
        if now >= self.next_write:
            self.next_write += (math.floor((now - self.next_write) / period) + 1) * period
            return True
        return False


def main():
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from diagnostic_msgs.msg import DiagnosticArray
    from std_msgs.msg import String
    from point_lio_enhance.msg import LioInfo

    class Recorder(Node):
        def __init__(self):
            super().__init__('navigation_diagnostics')
            def param(name, default):
                return self.declare_parameter(name, default).value
            rate = float(param('rate_hz', 1.0))
            idle_period = float(param('idle_period_s', 60.0))
            self.active_timeout = float(param('active_timeout_s', 5.0))
            file_bytes = int(param('file_bytes', 20971520))
            file_count = int(param('file_count', 5))
            min_free = int(param('min_free_bytes', 1073741824))
            if (not math.isfinite(rate) or not 0 < rate <= 5 or
                    not math.isfinite(idle_period) or idle_period < 1 or
                    not math.isfinite(self.active_timeout) or self.active_timeout <= 0 or
                    file_bytes < 65536 or not 2 <= file_count <= 20 or min_free < 0):
                raise ValueError('Invalid diagnostic logging rate/storage parameters')
            self.journal = BoundedJournal(param('directory', '~/.local/state/longan-codex/navigation_diagnostics'),
                                          file_bytes, file_count, min_free)
            self.schedule = SnapshotSchedule(1.0 / rate, idle_period)
            self.samples = {}
            self.tracking_transitions = TrackingTransitions()
            self.navigation_parse_time = float('-inf')
            self.start_monotonic = time.monotonic()
            self.last_error = float('-inf')
            qos = qos_profile_sensor_data
            self.create_subscription(Odometry, '/Odometry_to_base_link', self.odom, qos)
            self.create_subscription(LioInfo, '/point_lio_enhance/lio_info', self.lio, qos)
            self.create_subscription(DiagnosticArray, '/g1/sensors/status', self.sensors, qos)
            self.create_subscription(DiagnosticArray, '/point_lio_enhance/tracking_status',
                                     self.tracking, qos)
            self.create_subscription(String, '/g1/navigation/state', self.navigation, qos)
            self.timer = self.create_timer(min(0.25, 1.0 / rate), self.snapshot,
                                           clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.get_logger().info('Passive navigation diagnostics: %s, %.1f Hz, %d files x %d bytes'
                                   % (self.journal.directory, rate, file_count, file_bytes))

        def cache(self, name, source_stamp_ns, data):
            previous = self.samples.get(name)
            self.samples[name] = dict(source_stamp_ns=source_stamp_ns,
                                      received_monotonic=time.monotonic(),
                                      data_monotonic=time.monotonic(),
                                      count=(previous['count'] if previous else 0) + 1, data=data)

        def odom(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            v, w = msg.twist.twist.linear, msg.twist.twist.angular
            self.cache('odometry', stamp_ns(msg.header.stamp), dict(
                frame_id=msg.header.frame_id, child_frame_id=msg.child_frame_id,
                position=[p.x, p.y, p.z], orientation_xyzw=[q.x, q.y, q.z, q.w],
                linear_velocity_child=[v.x, v.y, v.z], angular_velocity_child=[w.x, w.y, w.z]))

        def lio(self, msg):
            self.cache('lio_info', stamp_ns(msg.header.stamp),
                       {k: getattr(msg, k) for k in msg.get_fields_and_field_types() if k != 'header'})

        def sensors(self, msg):
            self.cache('sensor_input', stamp_ns(msg.header.stamp),
                       diagnostic_entries(msg, 'g1_sensor_input'))

        def tracking(self, msg):
            entries = diagnostic_entries(msg, 'g1_lio_tracking')
            stamp = stamp_ns(msg.header.stamp)
            self.cache('tracking_status', stamp, dict(
                entries=entries,
                recent_transitions=self.tracking_transitions.observe(stamp, entries)))

        def navigation(self, msg):
            now = time.monotonic()
            if now - self.navigation_parse_time < 1.0:
                previous = self.samples.get('navigation')
                if previous:
                    previous['received_monotonic'] = now
                    previous['count'] += 1
                return
            self.navigation_parse_time = now
            try:
                if len(msg.data) > 65536:
                    self.cache('navigation', None, dict(parse_error='state_too_large'))
                    return
                data = json.loads(msg.data)
                if not isinstance(data, dict):
                    return
                self.cache('navigation', data.get('pose_stamp_ns'), navigation_summary(data))
            except (ValueError, TypeError):
                self.cache('navigation', None, dict(parse_error=True))

        def snapshot(self):
            now = time.monotonic()
            active = any(now - s['received_monotonic'] <= self.active_timeout
                         for s in self.samples.values())
            if not self.schedule.due(now, active):
                return
            ros_now = self.get_clock().now().nanoseconds
            sources = {}
            for name, s in self.samples.items():
                source = s['source_stamp_ns']
                sources[name] = dict(source_stamp_ns=source,
                                     source_age_s=((ros_now - source) * 1e-9
                                                   if isinstance(source, int) else None),
                                     received_age_s=now - s['received_monotonic'],
                                     summary_age_s=now - s['data_monotonic'],
                                     received_count=s['count'], data=s['data'])
            row = dict(schema=1, ros_stamp_ns=ros_now,
                       uptime_monotonic_s=now - self.start_monotonic,
                       active_sources=active, sources=sources)
            try:
                memory = {}
                for line in Path('/proc/meminfo').read_text(encoding='utf-8').splitlines():
                    key, value = line.split(':', 1)
                    if key in ('MemAvailable', 'MemTotal', 'SwapFree', 'SwapTotal'):
                        memory[key + '_bytes'] = int(value.split()[0]) * 1024
                row['resources'] = dict(load_average_1_5_15m=os.getloadavg(), memory=memory)
            except (OSError, ValueError):
                row['resources'] = dict(unavailable=True)
            try:
                status = self.journal.write(row)
            except (OSError, ValueError, TypeError) as error:
                status = type(error).__name__
            if status != 'written' and now - self.last_error >= 60:
                self.last_error = now
                self.get_logger().warning('Diagnostic log write skipped: ' + status)

    rclpy.init()
    node = None
    try:
        node = Recorder()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.journal.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
