"""Run the shared G1 RealSense RGB-D stream with a foreground owner."""
import argparse
import os
import signal
import sys
import threading

import yaml

import camera_control


def run(show_preview):
    from rgbd_preview import preview, require_display, wait_ready

    if show_preview:
        try:
            require_display()
        except RuntimeError as exc:
            print(exc, file=sys.stderr)
            return 1

    config = camera_control.ROOT / 'instinct_onboard/configs/g1_four_policies.yaml'
    with config.open(encoding='utf-8') as stream:
        camera = yaml.safe_load(stream)['camera']
    color, depth = camera['color_zmq_addr'], camera['history_zmq_addr']
    pid = os.getpid()
    owner = 'rgbd:{}'.format(pid)
    stopped = threading.Event()
    acquiring = True

    def stop(signum, frame):
        stopped.set()
        if acquiring:
            raise KeyboardInterrupt

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    result = 0
    try:
        print('正在连接共享 RealSense 相机…', flush=True)
        capture = camera_control.acquire(owner, pid, config)
        acquiring = False
        if show_preview:
            preview(color, depth, stopped)
        else:
            wait_ready(color, depth, stopped)
            if not stopped.is_set():
                print('RGB 和深度图已就绪。按 Ctrl+C 退出。', flush=True)
            while not stopped.wait(1):
                if not camera_control._alive(capture['pid']):
                    raise RuntimeError('共享相机进程已退出')
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print('RGB-D 采集失败：{}'.format(exc), file=sys.stderr)
        result = 1
    finally:
        acquiring = False
        try:
            camera_control.release(owner)
        except Exception as exc:
            print('释放共享相机失败：{}'.format(exc), file=sys.stderr)
            result = 1
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='单独启动 G1 的共享 RealSense RGB-D 采集')
    parser.add_argument('--preview', action='store_true', help='在本机图形桌面同时显示彩色图和深度图')
    sys.exit(run(parser.parse_args().preview))
