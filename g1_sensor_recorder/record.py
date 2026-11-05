#!/usr/bin/env python3
"""Record shared RealSense streams and existing Livox DDS topics in one session."""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import zmq
from camera_control import acquire, release
from time_sync import LivoxTimeSync


def write_session_readme(folder, metadata):
    lines = ['# 本次传感器录制', '',
             '- 会话目录：`' + folder.name + '`',
             '- 录制模式：' + ('仅 Livox 点云/IMU' if metadata['mode'] == 'livox_only'
                            else 'RealSense 深度/RGB/加速度/角速度 + Livox 点云/IMU'),
             '- 录制状态：' + ('已正常结束' if metadata['completed'] else
                            ('未正常完成，参见 session.json 和 recorder.log'
                             if 'end_unix_ns' in metadata else '录制启动中或进行中'))]
    calibration_path = folder / 'camera_calibration.json'
    if calibration_path.exists():
        calibration = json.loads(calibration_path.read_text())
        lines += ['', '本次实际打开的相机配置（标称帧率；实测帧率见离线读取结果）：', '',
                  '| 数据流 | 格式 | 分辨率 | 标称 Hz |',
                  '| --- | --- | --- | --- |']
        for profile in calibration['profiles']:
            intrinsics = profile.get('intrinsics')
            size = '{}×{}'.format(intrinsics['width'], intrinsics['height']) if intrinsics else '—'
            lines.append('| {} | {} | {} | {} |'.format(
                profile['stream'], profile['format'], size, profile['fps']))
    if 'time_alignment_valid' in metadata:
        lines += ['', '- Livox 时间映射有效：`' + str(metadata['time_alignment_valid']).lower() + '`']
    template = Path(__file__).with_name('SESSION_README.md').read_text(encoding='utf-8')
    (folder / 'README.md').write_text('\n'.join(lines) + '\n\n' + template, encoding='utf-8')


def camera_request(operation, folder=None, timeout_ms=3000, owner=None):
    request = {'op': operation}
    if owner is not None:
        request['owner'] = owner
    if folder is not None:
        request['folder'] = str(folder.resolve())
    with zmq.Context() as context:
        with context.socket(zmq.REQ) as socket:
            socket.setsockopt(zmq.LINGER, 0)
            socket.setsockopt(zmq.SNDTIMEO, timeout_ms)
            socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
            socket.connect('tcp://127.0.0.1:5559')
            try:
                socket.send_json(request)
                response = socket.recv_json()
            except zmq.Again as error:
                raise RuntimeError('Shared camera did not respond; check shared_camera.log') from error
    if not response.get('ok'):
        raise RuntimeError(response.get('error', 'Shared camera request failed'))
    return response


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--livox-only', action='store_true')
    parser.add_argument('--seconds', type=float, default=0, help='0: until Ctrl+C')
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'recordings')
    parser.add_argument('--serial', default='243422073232')
    args = parser.parse_args()
    owner = 'record:' + str(os.getpid())
    try:
        camera_status = None if args.livox_only else acquire(owner, os.getpid())
        record_session(args, camera_status, owner)
    finally:
        if not args.livox_only:
            release(owner)


def record_session(args, camera_status, owner):
    if not args.livox_only:
        if camera_status['recording']:
            raise RuntimeError('Camera is already recording to ' + camera_status['folder'])
        if camera_status['calibration']['serial'] != args.serial:
            raise RuntimeError('Shared camera serial does not match --serial')
    folder = args.output / datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    folder.mkdir(parents=True)
    print('Session:', folder, flush=True)
    stop = False

    def request_stop(*_):
        nonlocal stop
        stop = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, request_stop)
    camera_started = False
    bag = None
    sync = None
    metadata = {'start_unix_ns': time.time_ns(), 'mode': 'livox_only' if args.livox_only else 'all',
                'livox_source': 'existing Unitree DDS; unmodified messages', 'camera_frame_counts': {},
                'clock_policy': 'original sensor timestamps retained; bag timestamps are host reception time',
                'completed': False}
    if camera_status is not None:
        metadata['camera_source'] = 'shared_realsense_capture'
        metadata['capture_id'] = camera_status['capture_id']
    try:
        write_session_readme(folder, metadata)
        shutil.copyfile(Path(__file__).with_name('verify_recording.py'), folder / 'verify_recording.py')
        sync = LivoxTimeSync(folder)
        with (folder / 'recorder.log').open('w') as log, (folder / 'clock.csv').open('w') as clock_file:
            clock_writer = csv.writer(clock_file)
            clock_writer.writerow(['host_unix_ns', 'host_monotonic_ns'])
            if args.livox_only:
                (folder / 'camera_timestamps.csv').write_text(
                    'stream,frame_number,sensor_timestamp_ms,timestamp_domain,host_unix_ns,host_monotonic_ns,aligned_unix_ns\n')
            command = ['ros2', 'bag', 'record', '-o', str(folder / 'livox'), '-b', '1073741824',
                       '--qos-profile-overrides-path', str(Path(__file__).with_name('qos.yaml')),
                       '/utlidar/cloud_livox_mid360', '/utlidar/imu_livox_mid360']
            bag = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            try:
                if not args.livox_only:
                    camera_started = True
                    camera_status = camera_request('start', folder, timeout_ms=30000, owner=owner)
                    metadata['capture_id'] = camera_status['capture_id']
                    write_session_readme(folder, metadata)
                begin = time.monotonic()
                last_camera_check = begin
                while not stop and (args.seconds <= 0 or time.monotonic() - begin < args.seconds):
                    if bag.poll() is not None:
                        raise RuntimeError('ros2 bag exited; see recorder.log')
                    clock_writer.writerow([time.time_ns(), time.monotonic_ns()])
                    if camera_started and time.monotonic() - last_camera_check >= 1:
                        camera_status = camera_request('status')
                        if (camera_status['capture_id'] != metadata['capture_id'] or
                                not camera_status['recording'] or
                                camera_status['folder'] != str(folder.resolve()) or camera_status.get('error')):
                            raise RuntimeError('Shared camera recording stopped: ' + str(camera_status))
                        metadata['camera_frame_counts'] = camera_status['counts']
                        last_camera_check = time.monotonic()
                    time.sleep(0.1)
            finally:
                camera_error = None
                if camera_started:
                    try:
                        camera_status = camera_request('stop', folder, timeout_ms=30000)
                        metadata['camera_frame_counts'] = camera_status['counts']
                        metadata['camera_index_boundaries'] = camera_status.get('index_boundaries', {})
                        if camera_status.get('error'):
                            raise RuntimeError(camera_status['error'])
                    except Exception as error:
                        camera_error = error
                        metadata['camera_error'] = str(error)
                stopped_by_us = bag.poll() is None
                if stopped_by_us:
                    os.killpg(bag.pid, signal.SIGINT)
                bag.wait()
                metadata['rosbag_exit_code'] = bag.returncode
                # This robot's Foxy CLI returns 2 after a normal SIGINT flush.
                if bag.returncode != 0 and not (stopped_by_us and bag.returncode == 2):
                    raise RuntimeError('ros2 bag failed; see recorder.log')
                if camera_error is not None:
                    raise camera_error
        metadata['completed'] = True
    except Exception as error:
        metadata['error'] = str(error)
        raise
    finally:
        if sync is not None:
            metadata['time_alignment_valid'] = sync.close()['valid']
        metadata['end_unix_ns'] = time.time_ns()
        (folder / 'session.json').write_text(json.dumps(metadata, indent=2))
        write_session_readme(folder, metadata)
    print('Saved:', folder, flush=True)


if __name__ == '__main__':
    main()
