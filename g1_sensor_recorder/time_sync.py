"""Index original Livox stamps against the robot's internal NTP server."""
import bisect
import csv
import json
import socket
import sqlite3
import struct
import threading
import time
from array import array
from pathlib import Path


NTP_EPOCH_SECONDS = 2208988800


def _ntp_ns(data):
    seconds, fraction = struct.unpack('!II', data)
    return (seconds - NTP_EPOCH_SECONDS) * 1000000000 + fraction * 1000000000 // (1 << 32)


def query_ntp(server):
    """Return the standard four-timestamp NTP measurement without setting clocks."""
    packet = bytearray(48)
    packet[0] = 0x23
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(1.0)
        sock.connect((server, 123))
        t1, m1 = time.time_ns(), time.monotonic_ns()
        seconds, nanos = divmod(t1, 1000000000)
        packet[40:48] = struct.pack('!II', seconds + NTP_EPOCH_SECONDS,
                                    nanos * (1 << 32) // 1000000000)
        sock.send(packet)
        response = sock.recv(512)
        t4, m4 = time.time_ns(), time.monotonic_ns()
    if len(response) < 48 or response[24:32] != packet[40:48]:
        raise ValueError('NTP response length/originate timestamp mismatch')
    if response[0] >> 6 == 3 or response[0] & 7 != 4 or not 1 <= response[1] <= 15:
        raise ValueError('NTP server reports unsynchronized/invalid response')
    t2, t3 = _ntp_ns(response[32:40]), _ntp_ns(response[40:48])
    rtt = (t4 - t1) - (t3 - t2)
    return {'host_send_unix_ns': t1, 'server_receive_unix_ns': t2,
            'server_send_unix_ns': t3, 'host_receive_unix_ns': t4,
            'host_monotonic_ns': (m1 + m4) // 2,
            'host_mid_unix_ns': (t1 + t4) // 2,
            'server_minus_host_ns': ((t2 - t1) + (t3 - t4)) // 2,
            'roundtrip_ns': rtt, 'network_half_rtt_ns': max(0, rtt) // 2,
            'host_wall_step_during_query_ns': (t4 - t1) - (m4 - m1),
            'stratum': response[1],
            'server_root_dispersion_ns': struct.unpack('!I', response[8:12])[0] * 1000000000 // 65536}


def aligned_stamp_ns(original_stamp_ns, server_minus_host_ns):
    return int(original_stamp_ns) - int(server_minus_host_ns)


class LivoxTimeSync:
    """Start before recording; call close after rosbag has finished writing.

    NTP runs on a separate thread. Both Livox streams use the same internal
    clock mapping. No clock or original message stamp is modified.
    """

    def __init__(self, folder, ntp_server='192.168.123.161'):
        self.folder, self.ntp_server = Path(folder), ntp_server
        self.columns = ['topic', 'sample_index', 'header_ns', 'host_unix_ns', 'bag_file', 'bag_message_id']
        self.streams = {}
        self.ntp_samples, self.ntp_errors, self.clock_events = [], [], []
        self.closed = False
        self.stop_ntp = threading.Event()
        self.ntp_thread = threading.Thread(target=self._ntp_loop, daemon=True)
        self.ntp_thread.start()

    def _ntp_loop(self):
        def sample():
            try:
                value = query_ntp(self.ntp_server)
                if abs(value['host_wall_step_during_query_ns']) > 5000000:
                    self.clock_events.append({'reason': 'host_clock_step_during_NTP', 'measurement': value})
                if self.ntp_samples:
                    previous = self.ntp_samples[-1]
                    host_step = (value['host_mid_unix_ns'] - previous['host_mid_unix_ns']) - (value['host_monotonic_ns'] - previous['host_monotonic_ns'])
                    if abs(host_step) > 5000000:
                        self.clock_events.append({'reason': 'host_wall_clock_step_over_5ms', 'step_ns': host_step})
                    difference = abs(value['server_minus_host_ns'] - previous['server_minus_host_ns'])
                    network_bound = value['network_half_rtt_ns'] + previous['network_half_rtt_ns']
                    if difference > network_bound + 5000000:
                        self.clock_events.append({'reason': 'NTP_offset_change_over_5ms_plus_network_bounds',
                                                  'previous': previous, 'measurement': value})
                self.ntp_samples.append(value)
            except (OSError, ValueError) as error:
                self.ntp_errors.append({'host_unix_ns': time.time_ns(), 'error': str(error)})

        sample()
        while not self.stop_ntp.wait(5):
            sample()
        sample()

    def _index_bag(self):
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import Imu, PointCloud2

        topics = {'/utlidar/imu_livox_mid360': ('imu', Imu),
                  '/utlidar/cloud_livox_mid360': ('cloud', PointCloud2)}
        paths = sorted((self.folder / 'livox').glob('*.db3'),
                       key=lambda path: int(path.stem.rsplit('_', 1)[-1]))
        with (self.folder / 'livox_timestamps.csv').open('w', newline='') as target:
            writer = csv.writer(target)
            writer.writerow(self.columns)
            for path in paths:
                connection = sqlite3.connect(str(path))
                try:
                    rows = connection.execute(
                        'SELECT topics.name,messages.id,messages.timestamp,messages.data '
                        'FROM messages JOIN topics ON messages.topic_id=topics.id ORDER BY messages.id')
                    for name, message_id, unix_ns, data in rows:
                        if name not in topics:
                            continue
                        topic, msg_type = topics[name]
                        stamp = deserialize_message(data, msg_type).header.stamp
                        header_ns = int(stamp.sec) * 1000000000 + int(stamp.nanosec)
                        if topic not in self.streams:
                            self.streams[topic] = {'samples': 0, 'first_header_ns': header_ns,
                                                   'first_host_unix_ns': unix_ns}
                        stats = self.streams[topic]
                        if stats['samples'] and header_ns < stats['last_header_ns']:
                            self.clock_events.append({'reason': 'sensor_header_time_regressed',
                                                      'topic': topic, 'header_ns': header_ns,
                                                      'previous_header_ns': stats['last_header_ns']})
                        stats['samples'] += 1
                        stats.update(last_header_ns=header_ns, last_host_unix_ns=unix_ns)
                        writer.writerow([topic, stats['samples'], header_ns, unix_ns, path.name, message_id])
                finally:
                    connection.close()

    def close(self):
        if self.closed:
            return self.result
        self.closed = True
        self.stop_ntp.set()
        self.ntp_thread.join()
        self._index_bag()
        samples = self.ntp_samples
        valid = bool(samples) and not self.clock_events
        result = {
            'valid': valid,
            'method': 'four_timestamp_NTP_to_Unitree_internal_clock',
            'ntp_server': self.ntp_server,
            'mapping': 'aligned_unix_ns = original_header_ns - server_minus_host_ns',
            'interpolation': 'linear between NTP host midpoint Unix times; nearest measurement outside sampled interval',
            'index_source': 'every saved Livox message in rosbag2 SQLite, with bag filename and message id',
            'livox_clock_reference': 'Unitree internal time shared with this NTP server',
            'network_error_estimate': 'network_half_rtt_ns bounds path asymmetry; server_root_dispersion_ns is reported separately',
            'original_message_stamps_modified': False,
            'host_or_sensor_clock_modified': False,
            'ntp_samples': samples, 'ntp_errors': self.ntp_errors,
            'invalid_clock_events': self.clock_events, 'streams': self.streams,
        }
        for stats in self.streams.values():
            elapsed = stats['last_host_unix_ns'] - stats['first_host_unix_ns']
            sensor_elapsed = stats['last_header_ns'] - stats['first_header_ns']
            stats['receive_rate_hz'] = (stats['samples'] - 1) * 1e9 / elapsed if elapsed > 0 else None
            stats['header_rate_hz'] = (stats['samples'] - 1) * 1e9 / sensor_elapsed if sensor_elapsed > 0 else None
        positions = [sample['host_mid_unix_ns'] for sample in samples]
        residuals = {topic: array('q') for topic in self.streams}
        with (self.folder / 'livox_timestamps.csv').open(newline='') as source, \
                (self.folder / 'livox_aligned_timestamps.csv').open('w', newline='') as target:
            reader, writer = csv.DictReader(source), csv.writer(target)
            writer.writerow(self.columns + ['server_minus_host_ns', 'aligned_unix_ns',
                                             'receive_minus_aligned_ns', 'network_half_rtt_ns'])
            for row in reader:
                extra = ['', '', '', '']
                if valid:
                    unix_ns = int(row['host_unix_ns'])
                    index = bisect.bisect_right(positions, unix_ns)
                    a, b = samples[max(0, index - 1)], samples[min(len(samples) - 1, index)]
                    elapsed = b['host_mid_unix_ns'] - a['host_mid_unix_ns']
                    weight = (unix_ns - a['host_mid_unix_ns']) / elapsed if elapsed else 0
                    offset = round(a['server_minus_host_ns'] + weight * (b['server_minus_host_ns'] - a['server_minus_host_ns']))
                    aligned = aligned_stamp_ns(row['header_ns'], offset)
                    residual = int(row['host_unix_ns']) - aligned
                    bound = max(a['network_half_rtt_ns'], b['network_half_rtt_ns'])
                    extra = [offset, aligned, residual, bound]
                    residuals[row['topic']].append(residual)
                writer.writerow([row[column] for column in self.columns] + extra)
        for topic, values in residuals.items():
            ordered = sorted(values)
            if ordered:
                self.streams[topic]['receive_minus_aligned_ns'] = {
                    key: ordered[round((len(ordered) - 1) * q)]
                    for key, q in (('min', 0), ('p01', .01), ('p50', .5), ('p99', .99), ('max', 1))}
        (self.folder / 'time_alignment.json').write_text(json.dumps(result, indent=2))
        self.result = result
        return result
