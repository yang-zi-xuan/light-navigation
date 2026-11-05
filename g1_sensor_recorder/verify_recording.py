#!/usr/bin/env python3
"""Read a recorder session offline and write verification.json."""
import argparse
import csv
from datetime import timedelta
import json
from pathlib import Path
import sqlite3
import threading


def add_sample(streams, name, timestamp_ns, frame_number=None):
    if name not in streams:
        streams[name] = {'count': 0, 'first_timestamp_ns': timestamp_ns,
                         'last_timestamp_ns': timestamp_ns, 'nonincreasing_timestamps': 0}
        if frame_number is not None:
            streams[name].update(first_frame_number=frame_number, last_frame_number=frame_number,
                                 frame_number_gaps=0, nonincreasing_frame_numbers=0)
    stats = streams[name]
    if stats['count']:
        if timestamp_ns <= stats['last_timestamp_ns']:
            stats['nonincreasing_timestamps'] += 1
        if frame_number is not None:
            step = frame_number - stats['last_frame_number']
            stats['frame_number_gaps'] += max(0, step - 1)
            stats['nonincreasing_frame_numbers'] += int(step <= 0)
    stats['count'] += 1
    stats['last_timestamp_ns'] = timestamp_ns
    if frame_number is not None:
        stats['last_frame_number'] = frame_number


def finish_rates(streams):
    for stats in streams.values():
        elapsed = stats['last_timestamp_ns'] - stats['first_timestamp_ns']
        stats['duration_seconds'] = elapsed / 1e9
        stats['fps'] = (stats['count'] - 1) * 1e9 / elapsed if elapsed > 0 else None
    return streams


def camera_index(folder):
    streams, domains = {}, {}
    with (folder / 'camera_timestamps.csv').open(newline='') as source:
        for row in csv.DictReader(source):
            name = row['stream']
            add_sample(streams, name, round(float(row['sensor_timestamp_ms']) * 1e6),
                       int(row['frame_number']))
            domains.setdefault(name, set()).add(row['timestamp_domain'])
    for name, stats in streams.items():
        stats['timestamp_domains'] = sorted(domains[name])
    return finish_rates(streams)


def livox_bag(folder):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    streams = {}
    files = sorted((folder / 'livox').glob('*.db3'),
                   key=lambda p: int(p.stem.rsplit('_', 1)[-1]))
    if not files:
        raise FileNotFoundError('No livox/*.db3 files')
    for path in files:
        with sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True) as database:
            topics = {key: (name, msg_type, get_message(msg_type))
                      for key, name, msg_type in database.execute('SELECT id, name, type FROM topics')}
            for topic_id, receive_ns, data in database.execute(
                    'SELECT topic_id, timestamp, data FROM messages ORDER BY timestamp, id'):
                name, msg_type, message_class = topics[topic_id]
                message = deserialize_message(data, message_class)
                stamp = message.header.stamp
                add_sample(streams, name, int(stamp.sec) * 1000000000 + int(stamp.nanosec))
                stats = streams[name]
                stats.setdefault('type', msg_type)
                stats.setdefault('first_receive_timestamp_ns', receive_ns)
                stats['last_receive_timestamp_ns'] = receive_ns
                stats['serialized_bytes'] = stats.get('serialized_bytes', 0) + len(data)
                if hasattr(message, 'point_step'):
                    points = int(message.width) * int(message.height)
                    stats['total_points'] = stats.get('total_points', 0) + points
                    stats['min_points_per_frame'] = min(stats.get('min_points_per_frame', points), points)
                    stats['max_points_per_frame'] = max(stats.get('max_points_per_frame', points), points)
                    stats.setdefault('point_step_bytes', int(message.point_step))
                    stats.setdefault('fields', [{'name': f.name, 'offset': f.offset,
                                                  'datatype': f.datatype, 'count': f.count}
                                                 for f in message.fields])
    for stats in streams.values():
        elapsed = stats['last_receive_timestamp_ns'] - stats['first_receive_timestamp_ns']
        stats['receive_fps'] = (stats['count'] - 1) * 1e9 / elapsed if elapsed > 0 else None
    return finish_rates(streams)


def camera_bag(folder):
    import pyrealsense2 as rs

    context = rs.context()
    device = context.load_device(str(folder / 'realsense.bag'))
    playback = device.as_playback()
    playback.set_real_time(False)
    streams, opened, started = {}, [], []
    lock, stopped = threading.Lock(), threading.Event()
    collecting = False

    def status_changed(status):
        if status == rs.playback_status.stopped:
            stopped.set()

    def callback(frame):
        with lock:
            if not collecting:
                return
            profile = frame.get_profile()
            name = str(profile.stream_type())
            add_sample(streams, name, round(frame.get_timestamp() * 1e6), frame.get_frame_number())
            stats = streams[name]
            stats.setdefault('format', str(profile.format()))
            stats.setdefault('profile_fps', profile.fps())
            if profile.is_video_stream_profile():
                video = profile.as_video_stream_profile()
                stats.setdefault('width', video.width())
                stats.setdefault('height', video.height())

    playback.set_status_changed_callback(status_changed)
    try:
        for sensor in device.query_sensors():
            profiles = sensor.get_stream_profiles()
            if profiles:
                sensor.open(profiles)
                opened.append(sensor)
        playback.pause()
        for sensor in opened:
            sensor.start(callback)
            started.append(sensor)
            playback.pause()
        # Start all recorded sensors before counting, then replay from the beginning.
        playback.seek(timedelta(0))
        with lock:
            streams.clear()
            collecting = True
        stopped.clear()
        playback.resume()
        stopped.wait()
    finally:
        for sensor in reversed(started):
            sensor.stop()
        for sensor in reversed(opened):
            sensor.close()
    return finish_rates(streams)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    folder = parser.parse_args().session.resolve()
    if not folder.is_dir():
        parser.error('Session directory does not exist: ' + str(folder))
    files = {str(path.relative_to(folder)): path.stat().st_size
             for path in folder.rglob('*') if path.is_file() and path.name != 'verification.json'}
    result = {'session': str(folder), 'total_bytes': sum(files.values()), 'files_bytes': files}
    if (folder / 'camera_calibration.json').exists():
        result['camera_profiles'] = json.loads((folder / 'camera_calibration.json').read_text())['profiles']
    for name, reader in (('camera_index', camera_index), ('livox_bag', livox_bag),
                         ('camera_bag', camera_bag)):
        if name == 'camera_bag' and not (folder / 'realsense.bag').exists():
            result[name] = {'status': 'not_present'}
            continue
        print('Reading ' + name + ' ...', flush=True)
        try:
            result[name] = {'status': 'read', 'streams': reader(folder)}
        except Exception as error:
            result[name] = {'status': 'error', 'error': str(error)}
    if (folder / 'time_alignment.json').exists():
        result['time_alignment'] = json.loads((folder / 'time_alignment.json').read_text())
    index = result['camera_index'].get('streams', {})
    replay = result['camera_bag'].get('streams', {})
    result['camera_count_comparison'] = {
        name: {'index_count': index.get(name, {}).get('count', 0),
               'bag_count': replay.get(name, {}).get('count', 0),
               'bag_minus_index': replay.get(name, {}).get('count', 0) - index.get(name, {}).get('count', 0)}
        for name in sorted(set(index) | set(replay))}
    (folder / 'verification.json').write_text(json.dumps(result, indent=2))
    print('Total: {:.3f} GiB'.format(result['total_bytes'] / 2**30))
    for name in ('camera_index', 'livox_bag', 'camera_bag'):
        section = result[name]
        if section['status'] != 'read':
            print(name + ': ' + section.get('error', section['status']))
        for stream, stats in section.get('streams', {}).items():
            fps = '{:.3f}'.format(stats['fps']) if stats['fps'] is not None else 'n/a'
            gaps = ', frame-number gaps={}'.format(stats['frame_number_gaps']) if 'frame_number_gaps' in stats else ''
            print('{} {}: count={}, fps={}{}'.format(name, stream, stats['count'], fps, gaps))
    print('Camera bag minus index counts: ' + json.dumps(
        {name: values['bag_minus_index'] for name, values in result['camera_count_comparison'].items()}))
    if 'time_alignment' in result:
        print('Time alignment valid: ' + str(result['time_alignment'].get('valid')))
    print('Saved: ' + str(folder / 'verification.json'))


if __name__ == '__main__':
    main()
