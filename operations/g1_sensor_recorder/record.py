#!/usr/bin/env python3
"""Record shared RealSense color, depth and camera IMU streams."""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import time
import zmq
from camera_control import acquire, release


def write_session_readme(folder, metadata):
    lines = ['# 本次传感器录制', '',
             '- 会话目录：`' + folder.name + '`',
             '- 数据流：RealSense 深度、彩色、加速度和角速度',
             '- 录制状态：' + ('已正常结束' if metadata['completed'] else
                            ('未正常完成，参见 session.json'
                             if 'end_unix_ns' in metadata else '录制进行中'))]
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
    parser.add_argument('--seconds', type=float, default=0, help='0: until Ctrl+C')
    recorder = Path(__file__).resolve().parent
    legacy_output = recorder.parents[1] / 'g1_sensor_recorder/recordings'
    default_output = legacy_output if legacy_output.is_dir() else recorder / 'recordings'
    parser.add_argument('--output', type=Path, default=default_output)
    parser.add_argument('--serial', default='243422073232')
    args = parser.parse_args()
    owner = 'record:' + str(os.getpid())
    try:
        camera_status = acquire(owner, os.getpid())
        record_session(args, camera_status, owner)
    finally:
        release(owner)


def record_session(args, camera_status, owner):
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
    metadata = {'start_unix_ns': time.time_ns(), 'mode': 'camera',
                'camera_source': 'shared_realsense_capture', 'capture_id': camera_status['capture_id'],
                'camera_frame_counts': {}, 'completed': False}
    try:
        write_session_readme(folder, metadata)
        shutil.copyfile(Path(__file__).with_name('verify_recording.py'), folder / 'verify_recording.py')
        with (folder / 'clock.csv').open('w', newline='') as clock_file:
            clock_writer = csv.writer(clock_file)
            clock_writer.writerow(['host_unix_ns', 'host_monotonic_ns'])
            recording_error = None
            try:
                started = camera_request('start', folder, timeout_ms=30000, owner=owner)
                metadata['capture_id'] = started['capture_id']
                write_session_readme(folder, metadata)
                begin = last_camera_check = time.monotonic()
                while not stop and (args.seconds <= 0 or time.monotonic() - begin < args.seconds):
                    clock_writer.writerow([time.time_ns(), time.monotonic_ns()])
                    if time.monotonic() - last_camera_check >= 1:
                        status = camera_request('status')
                        if (status['capture_id'] != metadata['capture_id'] or not status['recording'] or
                                status['folder'] != str(folder.resolve()) or status.get('error')):
                            raise RuntimeError('Shared camera recording stopped: ' + str(status))
                        metadata['camera_frame_counts'] = status['counts']
                        last_camera_check = time.monotonic()
                    time.sleep(0.1)
            except BaseException as error:
                recording_error = error
                raise
            finally:
                try:
                    status = camera_request('stop', folder, timeout_ms=30000)
                    metadata['camera_frame_counts'] = status['counts']
                    metadata['camera_index_boundaries'] = status.get('index_boundaries', {})
                    if status.get('error'):
                        raise RuntimeError(status['error'])
                except Exception as error:
                    metadata['camera_error'] = str(error)
                    if recording_error is None:
                        raise
        metadata['completed'] = True
    except Exception as error:
        metadata['error'] = str(error)
        raise
    finally:
        metadata['end_unix_ns'] = time.time_ns()
        (folder / 'session.json').write_text(json.dumps(metadata, indent=2))
        write_session_readme(folder, metadata)
    print('Saved:', folder, flush=True)


if __name__ == '__main__':
    main()
