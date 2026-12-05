#!/usr/bin/env python3
"""Acquire or release the single camera capture shared by hiking and recording."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import zmq


WORKSPACE_ROOT = Path(__file__).resolve().parents[2]
DEPLOY_ROOT_ENV = os.environ.get('HIKING_DEPLOY_ROOT')
if DEPLOY_ROOT_ENV:
    ROOT = Path(DEPLOY_ROOT_ENV).expanduser().resolve()
else:
    ROOT = (WORKSPACE_ROOT / 'hiking_deploy_g1').resolve()
PID_FILE = ROOT / '.shared_camera.pid'
LOCK_FILE = ROOT / '.shared_camera.flock'
LOG_FILE = ROOT / '.d435_validation/shared_camera.log'
ADDRESS = 'tcp://127.0.0.1:5559'
# Includes native-video shutdown, two open/warm-up attempts and one camera reset.
STARTUP_TIMEOUT = 80
STARTUP_CANCEL_TIMEOUT = 15
CPU_SCHEDULER_CONFIG = Path('/etc/astra-cpu-scheduler.json')
INSTALLED_CPU_SCHEDULER = Path('/usr/local/lib/astra-cpu-scheduler/scheduler.py')
WORKSPACE_CPU_SCHEDULER = WORKSPACE_ROOT / 'operations/cpu_scheduler/scheduler.py'


class CameraBusyError(RuntimeError):
    """The streamer reported a persistent busy device and completed its cleanup."""


def _request(payload, timeout=5):
    context = zmq.Context()
    socket = context.socket(zmq.REQ)
    socket.setsockopt(zmq.SNDTIMEO, int(timeout * 1000))
    socket.setsockopt(zmq.RCVTIMEO, int(timeout * 1000))
    try:
        socket.connect(ADDRESS)
        socket.send_json(payload)
        reply = socket.recv_json()
    except zmq.Again as error:
        raise TimeoutError('Shared camera control timed out') from error
    finally:
        socket.close(0)
        context.term()
    if not reply.get('ok'):
        raise RuntimeError(reply.get('error', 'Shared camera request failed'))
    return reply


def _status():
    try:
        return _request({'op': 'status'}, timeout=0.5)
    except TimeoutError:
        return None


def _alive(pid):
    try:
        os.kill(pid, 0)
        stat = Path('/proc/{}/stat'.format(pid)).read_text()
        return stat.split(') ', 1)[1].split()[0] != 'Z'
    except (ProcessLookupError, FileNotFoundError):
        return False


def _saved_pid():
    try:
        raw = PID_FILE.read_text(encoding='ascii').strip()
    except FileNotFoundError:
        return None
    if not raw:
        return None
    try:
        pid = int(raw)
    except ValueError:
        return None
    return pid if pid > 0 else None


def _save_pid(pid):
    temporary = PID_FILE.with_name(PID_FILE.name + '.tmp.' + str(os.getpid()))
    try:
        temporary.write_text(str(int(pid)), encoding='ascii')
        os.replace(str(temporary), str(PID_FILE))
    finally:
        if temporary.exists():
            temporary.unlink()


def _wait_stopped(pid):
    deadline = time.monotonic() + 30
    while _alive(pid):
        if time.monotonic() >= deadline:
            raise TimeoutError('Shared camera has not finished closing sensors and restoring video; see ' + str(LOG_FILE))
        time.sleep(0.1)
    if _saved_pid() == pid:
        PID_FILE.unlink(missing_ok=True)


def _log_tail(start_offset=0):
    if not LOG_FILE.exists():
        return ''
    with LOG_FILE.open('rb') as source:
        source.seek(max(0, start_offset, LOG_FILE.stat().st_size - 6000))
        return source.read().decode('utf-8', errors='replace')


def _cancel_start(process):
    """Only cancel the child we just created; let it restore the native video service."""
    if process.poll() is None:
        process.send_signal(signal.SIGTERM)
        try:
            process.wait(timeout=STARTUP_CANCEL_TIMEOUT)
        except subprocess.TimeoutExpired as error:
            raise RuntimeError(
                'Shared camera startup PID {} has not finished cleanup; no replacement was started. See {}'.format(
                    process.pid, LOG_FILE)) from error
    if _saved_pid() == process.pid:
        PID_FILE.unlink(missing_ok=True)


def _check_config(status, config, *, skip_existing_conflict=False):
    if config is None:
        return
    sys.path.insert(0, str(ROOT / 'instinct_onboard'))
    from instinct_onboard.policy_config import load_policy_config
    camera = load_policy_config(Path(config))['camera']
    size = camera['raw_size']
    if not isinstance(size, (list, tuple)) or len(size) != 2:
        raise ValueError('Camera raw_size must contain width and height')
    fields = (*size, camera.get('stream_fps', 60))
    requested = tuple(int(value) for value in fields)
    if (min(requested) <= 0 or requested[2] % 30
            or any(isinstance(value, bool) or (isinstance(value, float) and not value.is_integer()) for value in fields)):
        raise ValueError('Camera dimensions must be positive integers and FPS a positive multiple of 30')
    depth, = [p for p in status['calibration']['profiles'] if p['stream'] == 'stream.depth']
    actual = (depth['intrinsics']['width'], depth['intrinsics']['height'], depth['fps'])
    if any(type(value) is not int or value <= 0 for value in actual):
        raise ValueError('Malformed depth profile in shared camera status')
    if skip_existing_conflict:
        owners = status['owners']
        if (type(status['pid']) is not int or status['pid'] <= 0 or not isinstance(owners, dict)
                or any(not name or type(pid) is not int or pid <= 0 for name, pid in owners.items())):
            raise ValueError('Malformed identity in shared camera status')
    if actual != requested:
        message = 'Shared camera depth profile {} differs from requested {}'.format(actual, requested)
        if skip_existing_conflict:
            raise CameraBusyError(message + '; keeping the existing capture')
        raise RuntimeError(message + '; stop its current users before changing profiles')


def _capture_launch(capture_config, if_free=False):
    """Start the streamer that belongs to this config, including RGB when it supports it."""
    deploy = capture_config.resolve().parents[2]
    script = deploy / 'instinct_onboard/scripts/stream_depth_history.py'
    if not script.is_file():
        deploy = ROOT
        script = ROOT / 'instinct_onboard/scripts/stream_depth_history.py'
    environment = os.environ.copy()
    configured_python = environment.get('HIKING_ROS_PYTHON')
    python = deploy / '.venv/bin/python'
    if deploy == ROOT or not python.is_file():
        python = Path(configured_python) if configured_python else ROOT / '.venv/bin/python'
    if not python.is_file():
        raise FileNotFoundError('Shared camera Python not found: ' + str(python))
    color_bind = 'tcp://127.0.0.1:5558'
    for line in capture_config.read_text().splitlines():
        stripped = line.strip()
        if stripped.startswith('color_zmq_addr:'):
            color_bind = stripped.split(':', 1)[1].strip().strip('"').strip("'")
            break
    command = [str(python), '-u', str(script),
               '--config', str(capture_config.resolve()),
               '--raw-bind', 'tcp://127.0.0.1:5556', '--history-bind', 'tcp://127.0.0.1:5557']
    source = script.read_text(errors='replace')
    if if_free:
        if '--if-free' not in source:
            raise RuntimeError('Selected camera streamer does not support non-disruptive acquisition: ' + str(script))
        command.append('--if-free')
    if '--color-bind' in source:
        command.extend(['--color-bind', color_bind])
    environment['PYTHONPATH'] = str(deploy / 'instinct_onboard') + os.pathsep + environment.get('PYTHONPATH', '')
    # The shared stream must not inherit the first phone/controller owner's
    # priority. The scheduler execs in place, preserving the tracked child PID.
    installed = CPU_SCHEDULER_CONFIG.exists() or CPU_SCHEDULER_CONFIG.is_symlink()
    scheduler = INSTALLED_CPU_SCHEDULER if installed else WORKSPACE_CPU_SCHEDULER
    command = ['/usr/bin/python3', str(scheduler), 'run', 'critical-sensors', '--'] + command
    return deploy, command, environment


def acquire(owner, pid, config=None, *, if_free=False):
    """Register a live owner, starting shared capture only when absent."""
    if not owner or int(pid) <= 0:
        raise ValueError('A nonempty owner and positive PID are required')
    os.kill(int(pid), 0)
    with LOCK_FILE.open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        status = _status()
        saved_pid = _saved_pid()
        if status is None and saved_pid is not None and _alive(saved_pid):
            deadline = time.monotonic() + STARTUP_TIMEOUT
            while status is None and _alive(saved_pid) and time.monotonic() < deadline:
                time.sleep(0.1)
                status = _status()
            if status is None and _alive(saved_pid):
                raise RuntimeError('Shared camera process exists but its control interface is unavailable.\n' + _log_tail())
        if status is not None and status.get('shutting_down'):
            _wait_stopped(status['pid'])
            status = None
        if status is not None:
            _check_config(status, config, skip_existing_conflict=if_free)
        else:
            if saved_pid is not None:
                _wait_stopped(saved_pid)
            LOG_FILE.parent.mkdir(exist_ok=True)
            capture_config = (Path(config).expanduser().resolve() if config is not None
                              else ROOT / 'instinct_onboard/configs/g1_four_policies.yaml')
            deploy, command, environment = _capture_launch(capture_config, if_free=if_free)
            process = None
            try:
                with LOG_FILE.open('ab', buffering=0) as log:
                    startup_log_offset = log.tell()
                    process = subprocess.Popen(command, cwd=str(deploy), env=environment,
                                               stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                               start_new_session=True)
                _save_pid(process.pid)
                deadline = time.monotonic() + STARTUP_TIMEOUT
                while time.monotonic() < deadline:
                    status = _status()
                    if status is not None:
                        break
                    code = process.poll()
                    if code == os.EX_TEMPFAIL:
                        raise CameraBusyError('Shared camera is busy.\n' + _log_tail(startup_log_offset))
                    if code is not None:
                        raise RuntimeError('Shared camera startup failed.\n' + _log_tail(startup_log_offset))
                    time.sleep(0.1)
                if status is None:
                    raise TimeoutError('Shared camera did not become ready within {} seconds.\n{}'.format(
                        STARTUP_TIMEOUT, _log_tail(startup_log_offset)))
                # A new child must honor the requested profile in both acquisition modes.
                _check_config(status, config)
            except BaseException as failure:
                if process is not None:
                    try:
                        _cancel_start(process)
                    except Exception as error:
                        if isinstance(failure, CameraBusyError):
                            raise RuntimeError('Shared camera startup cleanup failed: {}'.format(error)) from error
                        print('Shared camera startup cleanup: {}'.format(error), file=sys.stderr)
                raise
        return _request({'op': 'acquire', 'owner': owner, 'pid': int(pid)})


def release(owner):
    """Release one owner and wait for final sensor/video cleanup if it was last."""
    with LOCK_FILE.open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        status = _status()
        if status is None:
            pid = _saved_pid()
            if pid is not None:
                _wait_stopped(pid)
            return {'ok': True, 'recording': False, 'owners': {}}
        result = _request({'op': 'release', 'owner': owner}, timeout=30)
        if result.get('shutting_down'):
            _wait_stopped(result['pid'])
        return result


def main():
    def terminate(signum, _frame):
        # The streamer has its own session; forward cancellation through acquire's cleanup.
        raise SystemExit(128 + signum)

    signal.signal(signal.SIGTERM, terminate)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('acquire', 'release'))
    parser.add_argument('--owner', required=True)
    parser.add_argument('--pid', type=int)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--if-free', action='store_true', help='Acquire without interrupting native video')
    args = parser.parse_args()
    if args.operation == 'acquire':
        if args.pid is None:
            parser.error('acquire requires --pid')
        try:
            result = acquire(args.owner, args.pid, args.config, if_free=args.if_free)
        except CameraBusyError as error:
            print(error, file=sys.stderr)
            return os.EX_TEMPFAIL
    else:
        result = release(args.owner)
    print(json.dumps({key: result[key] for key in ('recording', 'owners')}))


if __name__ == '__main__':
    sys.exit(main())
