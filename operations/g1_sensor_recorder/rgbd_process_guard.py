"""Stop previous local RGB-D frontends without stopping the shared camera."""
from dataclasses import dataclass
import os
from pathlib import Path
import re
import signal
import time


ENTRY = Path(__file__).resolve().with_name('rgbd_capture.py')
LEGACY_ENTRY = ENTRY.parents[2] / 'g1_sensor_recorder' / ENTRY.name


@dataclass(frozen=True)
class Process:
    pid: int
    start_time: int
    uid: int
    argv: tuple
    state: str = 'S'
    service: str = ''


def service_from_cgroup(text):
    for line in text.splitlines():
        components = line.split(':', 2)[-1].split('/')
        for index, component in enumerate(components):
            if re.fullmatch(r'user@[0-9]+\.service', component):
                # The user manager is a container, not a capture supervisor.
                components = components[index + 1:]
                break
        units = [part for part in components if part.endswith('.service')
                 and part not in {'ssh.service', 'sshd.service'}]
        if units:
            return units[-1]
    return ''


def read_process(pid):
    directory = Path('/proc') / str(pid)
    try:
        fields = (directory / 'stat').read_text().rpartition(')')[2].split()
        argv = tuple(value.decode(errors='replace') for value in
                     (directory / 'cmdline').read_bytes().split(b'\0') if value)
        return Process(int(pid), int(fields[19]), directory.stat().st_uid,
                       argv, fields[0], service_from_cgroup((directory / 'cgroup').read_text()))
    except (OSError, ValueError, IndexError):
        return None


def scan_processes():
    return [process for entry in Path('/proc').iterdir() if entry.name.isdigit()
            for process in [read_process(int(entry.name))] if process is not None]


def is_frontend(process, entry=ENTRY):
    if process.state in {'Z', 'X'} or not process.argv:
        return False
    args = process.argv
    if re.fullmatch(r'python(?:[0-9]+(?:\.[0-9]+)*)?', Path(args[0]).name):
        args = args[1:]
        if args[:1] == ('-u',):
            args = args[1:]
    if not args or not Path(args[0]).is_absolute():
        return False
    target = Path(args[0]).resolve()
    return target == entry or (entry == ENTRY and target == LEGACY_ENTRY)


def same_process(old, current):
    return (current is not None and current.start_time == old.start_time
            and current.uid == old.uid and current.state not in {'Z', 'X'})


def send_signal(process, number):
    if same_process(process, read_process(process.pid)):
        try:
            os.kill(process.pid, number)
        except ProcessLookupError:
            pass


def stop_previous(scan=scan_processes, read=read_process, send=send_signal,
                  clock=time.monotonic, sleep=time.sleep, announce=print,
                  grace=(65, 5), entry=ENTRY, matches=None, label='RGB-D 采集'):
    """Allow release() to finish; a stuck frontend prevents a new acquisition."""
    if matches is None:
        matches = lambda process: is_frontend(process, entry)
    selected = [process for process in scan()
                if process.pid != os.getpid() and matches(process)]
    # Validate all targets before sending the first signal.
    for process in selected:
        if process.uid != os.getuid():
            raise RuntimeError('旧 ' + label + '属于其他用户，PID: ' + str(process.pid))
        if process.service:
            raise RuntimeError('旧 ' + label + '由服务监管，请先停止该服务: ' + process.service)
    if not selected:
        return
    announce('正在关闭旧 ' + label + '，PID: ' + ','.join(str(p.pid) for p in selected))
    for number, timeout in zip((signal.SIGINT, signal.SIGTERM), grace):
        pending = [old for old in selected if same_process(old, read(old.pid))]
        for process in pending:
            send(process, number)
            if process.state in {'T', 't'}:
                send(process, signal.SIGCONT)
        deadline = clock() + timeout
        while any(same_process(old, read(old.pid)) for old in selected):
            if clock() >= deadline:
                break
            sleep(.1)
        else:
            announce('旧 ' + label + '已退出。')
            return
    raise RuntimeError('旧 ' + label + '尚未退出，本次未启动。')
