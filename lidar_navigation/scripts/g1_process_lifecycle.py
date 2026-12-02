#!/usr/bin/env python3
"""Own one launch tree with bounded shutdown and restart; no external stack control.

An optional companion tree (the actuator bridge) is supervised by the same owner
but restarted on its own: the main tree's automatic restarts never touch it, so
direct motion keeps working while localization and planning come back.
"""
import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import time
import uuid


# A generation that ran at least this long reached initialization and produced states, so its
# exit is a runtime fault, not a startup crash loop: restart at once and reset the backoff.
STARTED_SECONDS = 5.0
RESTART_DELAY_SECONDS = 0.2
# Only generations that die before STARTED_SECONDS back off, doubling up to this bound.
MAX_BACKOFF_SECONDS = 2.0


@dataclass(frozen=True)
class Process:
    pid: int
    ppid: int
    start_time: int
    uid: int
    argv: tuple
    state: str = 'S'
    owner_token: str = ''


def read_process(pid):
    directory = Path('/proc') / str(pid)
    try:
        fields = (directory/'stat').read_text().rpartition(')')[2].split()
        uid = directory.stat().st_uid
        argv = tuple(s.decode(errors='replace') for s in (directory/'cmdline').read_bytes().split(b'\0') if s)
        token = ''
        try:
            environment = dict(s.split(b'=', 1) for s in (directory/'environ').read_bytes().split(b'\0') if b'=' in s)
            token = environment.get(b'G1_PROCESS_OWNER', b'').decode()
        except PermissionError:
            pass  # Other users' processes cannot be owned by this instance.
        return Process(int(pid), int(fields[1]), int(fields[19]), uid, argv, fields[0], token)
    except (OSError, ValueError, IndexError):
        return None


def scan_processes():
    result = {}
    for path in Path('/proc').iterdir():
        if path.name.isdigit():
            process = read_process(int(path.name))
            if process:
                result[process.pid] = process
    return result


def send_signal(process, number):
    current = read_process(process.pid)
    if current and current.start_time == process.start_time and current.uid == process.uid:
        try:
            os.kill(process.pid, number)
        except ProcessLookupError:
            pass


def owned_state_path(root):
    return Path(root).resolve() / 'runtime' / 'process_owner.json'


def write_owned_state(root, state):
    path = owned_state_path(root)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(state, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    temporary.replace(path)


def owned_processes(state, token=None):
    # A per-instance environment token survives reparenting and detached helper
    # processes. Every signal still verifies PID/start_time/UID at send time.
    token = token or state['token']
    return {pid: process for pid, process in scan_processes().items()
            if process.uid == state['uid'] and process.owner_token == token
            and process.state not in {'Z', 'X'}}


def owner_tokens(state):
    return [token for token in (state['token'], state.get('companion_token')) if token]


def stop_owned_children(state, grace=(2.0, 1.0, 1.0), token=None):
    for number, timeout in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL), grace):
        deadline = time.monotonic()+timeout
        sent = set()
        while True:
            pending = owned_processes(state, token)
            if not pending:
                return
            for process in pending.values():
                # First let launch propagate SIGINT; later stages reach every
                # remaining descendant, including newly orphaned processes.
                if number == signal.SIGINT and process.ppid in pending:
                    continue
                identity = (process.pid, process.start_time)
                if identity not in sent:
                    send_signal(process, number)
                    if process.state in {'T', 't'}:
                        send_signal(process, signal.SIGCONT)
                    sent.add(identity)
            if time.monotonic() >= deadline:
                break
            time.sleep(.05)
    remaining = owned_processes(state, token)
    if remaining:
        raise RuntimeError('本次雷达子进程仍未退出，禁止重启。PID: '+','.join(map(str, remaining)))


def read_owned_state(root):
    path = owned_state_path(root)
    try:
        state = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        return None
    if (state.get('root') != str(Path(root).resolve()) or state.get('uid') != os.getuid()
            or not isinstance(state.get('token'), str) or len(state['token']) != 32
            or not isinstance(state.get('pid'), int) or state['pid'] <= 1
            or not isinstance(state.get('start_time'), int)
            or ('companion_token' in state and (not isinstance(state['companion_token'], str)
                                                or len(state['companion_token']) != 32))):
        raise RuntimeError('雷达生命周期身份文件无效，未发送信号：'+str(path))
    return state


def shutdown_owned(root):
    state = read_owned_state(root)
    if state is None:
        print('本工作区没有托管雷达实例。', flush=True)
        return
    owner = read_process(state['pid'])
    if owner and (owner.start_time != state['start_time'] or owner.uid != state['uid']):
        # The saved PID was reused. Only token-identified descendants belong to
        # this old instance; never signal the unrelated new PID owner.
        owner = None
    if owner:
        expected_script = str(Path(root).resolve()/'scripts'/'g1_process_lifecycle.py')
        if '--run-owned' not in owner.argv or expected_script not in owner.argv:
            raise RuntimeError('雷达 owner 命令与身份文件不符，未发送信号。')
        send_signal(owner, signal.SIGTERM)
        if owner.state in {'T', 't'}:
            send_signal(owner, signal.SIGCONT)
        deadline = time.monotonic()+6.0
        while time.monotonic() < deadline:
            current = read_process(owner.pid)
            if not current or current.start_time != owner.start_time or current.state in {'Z', 'X'}:
                break
            time.sleep(.05)
        else:
            # Explicit shutdown remains bounded even if the owner itself is stuck.
            for token in owner_tokens(state):
                stop_owned_children(state, token=token)
            send_signal(owner, signal.SIGKILL)
            deadline = time.monotonic()+1.0
            while time.monotonic() < deadline:
                current = read_process(owner.pid)
                if not current or current.start_time != owner.start_time or current.state in {'Z', 'X'}:
                    break
                time.sleep(.05)
            else:
                raise RuntimeError('雷达 owner 尚未退出，启动锁继续保留。')
    for token in owner_tokens(state):
        stop_owned_children(state, token=token)
    current = read_owned_state(root)
    if current and current['token'] == state['token']:
        owned_state_path(root).unlink(missing_ok=True)
    print('本工作区雷达实例已停止。', flush=True)


def clear_controller_selection(root):
    """Forget the controller this owner was started with (see controller_selection.py)."""
    path = Path(root).resolve() / 'runtime' / 'controller.json'
    try:
        if json.loads(path.read_text(encoding='utf-8')).get('owner_pid') == os.getpid():
            path.unlink()
    except (OSError, ValueError, AttributeError):
        pass


def run_owned(root, command, startup_lock_fd=None, companion=None):
    if command and command[0] == '--':
        command = command[1:]
    if not command:
        raise ValueError('missing launch command')
    root = str(Path(root).resolve())
    # The caller already owns the startup lock, so a previous dead owner's
    # remaining token-labelled children can be removed without racing a start.
    old = read_owned_state(root)
    if old:
        old_owner = read_process(old['pid'])
        if old_owner and old_owner.start_time == old['start_time'] and old_owner.state not in {'Z', 'X'}:
            raise RuntimeError('存在仍活动的雷达 owner，拒绝覆盖其身份。')
        for token in owner_tokens(old):
            if os.environ.get('G1_SONIC_SPLIT_RADAR') == '1':
                if owned_processes(old, token):
                    raise RuntimeError('旧雷达或运动桥仍有子进程，请先退出旧实例。')
            else:
                stop_owned_children(old, token=token)
    owner = read_process(os.getpid())
    state = dict(root=root, uid=os.getuid(), pid=os.getpid(), start_time=owner.start_time,
                 token=uuid.uuid4().hex, phase='starting', attempt=0)
    if companion:
        state.update(companion_token=uuid.uuid4().hex, companion_phase='starting', companion_attempt=0)
    stopping = False
    conflict = False
    companion_child = None
    companion_started = companion_due = 0.0

    def supervise_companion():
        """Keep the companion tree running; its exits never restart the main tree."""
        nonlocal companion_child, companion_started, companion_due, conflict
        if not companion or stopping or conflict:
            return
        now = time.monotonic()
        if companion_child is not None:
            if companion_child.poll() is None:
                return
            ran = now-companion_started
            stop_owned_children(state, token=state['companion_token'])
            companion_child.wait(timeout=1)
            code = companion_child.returncode
            companion_child = None
            if code == 73:
                print('G1 actuator bridge ownership conflict; automatic retry cancelled', flush=True)
                conflict = True
                return
            if ran >= STARTED_SECONDS:
                state['companion_attempt'] = 0
                delay = RESTART_DELAY_SECONDS
            else:
                delay = min(MAX_BACKOFF_SECONDS,
                            RESTART_DELAY_SECONDS * 2**min(max(state['companion_attempt'], 1)-1, 4))
            companion_due = now+delay
            state.update(companion_phase='backoff', companion_last_exit=code, companion_retry_seconds=delay)
            write_owned_state(root, state)
            print('G1 actuator bridge exited {}; retry in {:.1f}s'.format(code, delay), flush=True)
            return
        if now < companion_due:
            return
        env = dict(os.environ, G1_PROCESS_OWNER=state['companion_token'])
        companion_child = subprocess.Popen(companion, cwd=root, env=env, stdin=subprocess.DEVNULL,
                                           close_fds=True, start_new_session=True)
        companion_started = now
        state.update(companion_phase='running', companion_pid=companion_child.pid,
                     companion_attempt=state['companion_attempt']+1)
        write_owned_state(root, state)
        print('G1 actuator bridge launch PID {}, attempt {}'.format(companion_child.pid, state['companion_attempt']),
              flush=True)

    def stop_requested(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop_requested)
    signal.signal(signal.SIGTERM, stop_requested)
    # A foreground SSH/terminal hangup is an explicit stop. The launch child
    # lives in its own session, so the default SIGHUP action would leave it
    # orphaned while releasing the owner's locks and automatic supervision.
    signal.signal(signal.SIGHUP, stop_requested)
    child = None
    result = 0
    try:
        write_owned_state(root, state)
        # The actuator outlet starts first and outlives every main-tree restart.
        supervise_companion()
        while not stopping and not conflict:
            started = time.monotonic()
            state.update(phase='running', attempt=state['attempt']+1)
            env = dict(os.environ, G1_PROCESS_OWNER=state['token'])
            child = subprocess.Popen(command, cwd=root, env=env, stdin=subprocess.DEVNULL,
                                     close_fds=True, start_new_session=True)
            state['launch_pid'] = child.pid
            write_owned_state(root, state)
            if startup_lock_fd is not None:
                os.close(startup_lock_fd)
                startup_lock_fd = None
            print('G1 stack launch PID {}, attempt {}'.format(child.pid, state['attempt']), flush=True)
            while not stopping and not conflict and child.poll() is None:
                supervise_companion()
                time.sleep(.05)
            # Cleanup time does not make a failed startup a healthy generation.
            run_seconds = time.monotonic()-started
            stop_owned_children(state)
            child.wait(timeout=1)
            if stopping:
                break
            if conflict:
                result = 73
                break
            if child.returncode == 73:
                # Entrypoints reserve 73 for an existing owner/component. Retrying
                # this refusal would fight another live workspace indefinitely.
                print('G1 stack startup ownership conflict; automatic retry cancelled', flush=True)
                result = 73
                break
            # Whole launch generation restarts: map origin, manager and targets
            # are recreated together. No remembered goal is sent after restart.
            if run_seconds >= STARTED_SECONDS:
                state['attempt'] = 0
                delay = RESTART_DELAY_SECONDS
            else:
                # Bound the exponent as well as the delay for persistent failure.
                delay = min(MAX_BACKOFF_SECONDS, RESTART_DELAY_SECONDS * 2**min(state['attempt']-1, 4))
            state.update(phase='backoff', last_exit=child.returncode, retry_seconds=delay)
            write_owned_state(root, state)
            print('G1 stack launch exited {}; retry in {:.1f}s'.format(child.returncode, delay), flush=True)
            deadline = time.monotonic()+delay
            while not stopping and not conflict and time.monotonic() < deadline:
                supervise_companion()
                time.sleep(.05)
            if conflict:
                result = 73
                break
    finally:
        state['phase'] = 'stopping'
        write_owned_state(root, state)
        stop_owned_children(state)
        if child is not None:
            child.wait(timeout=1)
        if companion:
            stop_owned_children(state, token=state['companion_token'])
            if companion_child is not None:
                companion_child.wait(timeout=1)
        current = read_owned_state(root)
        if current and current['token'] == state['token']:
            owned_state_path(root).unlink(missing_ok=True)
        clear_controller_selection(root)
    return result


def status_owned(root):
    state = read_owned_state(root)
    if state is None:
        print(json.dumps({'phase': 'stopped', 'root': str(Path(root).resolve()), 'owner_alive': False}))
        return
    owner = read_process(state['pid'])
    alive = bool(owner and owner.start_time == state['start_time'] and owner.uid == state['uid']
                 and owner.state not in {'Z', 'X'})
    result = dict(state, owner_alive=alive,
                  owned_pids=sorted(pid for token in owner_tokens(state) for pid in owned_processes(state, token)))
    if not alive:
        result['phase'] = 'orphaned' if result['owned_pids'] else 'stopped'
    print(json.dumps(result, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--startup-lock-fd', type=int, help='Inherited startup transaction lock; released after owner registration')
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--run-owned', metavar='WORKSPACE')
    mode.add_argument('--shutdown-owned', metavar='WORKSPACE')
    mode.add_argument('--status-owned', metavar='WORKSPACE')
    parser.add_argument('--companion', help='Second launch command, supervised by this owner but restarted on its own')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    try:
        if args.startup_lock_fd is not None and (args.startup_lock_fd < 3 or not args.run_owned):
            raise ValueError('startup lock descriptor requires --run-owned and fd >= 3')
        if args.companion is not None and not args.run_owned:
            raise ValueError('--companion requires --run-owned')
        if args.run_owned:
            companion = shlex.split(args.companion) if args.companion else None
            return run_owned(args.run_owned, args.command, args.startup_lock_fd, companion)
        if args.shutdown_owned:
            shutdown_owned(args.shutdown_owned)
        else:
            status_owned(args.status_owned)
        return 0
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as error:
        parser.exit(1, str(error)+'\n')


if __name__ == '__main__':
    raise SystemExit(main())
