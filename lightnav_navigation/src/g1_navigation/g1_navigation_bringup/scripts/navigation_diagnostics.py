#!/usr/bin/env python3
"""Passively retain bounded, low-rate navigation evidence; never publish commands."""
import json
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
    # Preserve bounded controller evidence without paths or camera payloads.
    keys = ('session_id', 'generation', 'has_goal', 'has_path', 'mode', 'reason',
            'entry_progress_index', 'progress_index', 'cross_track_m', 'heading_error_rad',
            'steering_yaw_rad', 'lateral_intent',
            'measured_vx_m_s', 'measured_vy_m_s', 'measured_yaw_rad_s', 'command_vx_m_s', 'command_vy_m_s',
            'command_yaw_rad_s', 'course_speed_limit_m_s', 'speed_limit_m_s')
    return {key: data[key] for key in keys if key in data}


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
    from diagnostic_msgs.msg import DiagnosticArray
    from std_msgs.msg import String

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
            self.navigation_parse_time = float('-inf')
            self.start_monotonic = time.monotonic()
            self.last_error = float('-inf')
            qos = qos_profile_sensor_data
            self.create_subscription(DiagnosticArray, '/g1/navigation_bridge/status',
                                     self.bridge, qos)
            self.create_subscription(String, '/g1/controller/status', self.navigation, qos)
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

        def bridge(self, msg):
            self.cache('bridge', stamp_ns(msg.header.stamp),
                       diagnostic_entries(msg, 'navigation_bridge_ros'))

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
                self.cache('navigation', None, navigation_summary(data))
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
