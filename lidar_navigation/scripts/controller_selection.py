#!/usr/bin/env python3
"""Controller selection for the actuator outlet: validate, check conflicts, record.

The operator picks the locomotion controller when starting the lidar motion
mode. This script never talks to the robot: it reads /proc and writes one small
runtime file that the tool layer reads to learn which controller was selected.
"""
import argparse
import json
import os
from pathlib import Path
import sys
import time

CONTROLLERS = ('custom', 'official', 'sonic')
END_EFFECTORS = ('rubber_hand', 'dex3', 'inspire_dfq')
# The custom policy controller: releases the official mode and writes every motor.
CUSTOM_CONTROLLER_PROGRAMS = {'g1_four_policies'}
CUSTOM_CONTROLLER_SCRIPTS = {'g1_multi_policy.py'}


def selection_path(root):
    return Path(root).resolve() / 'runtime' / 'controller.json'


def custom_controller_pids(proc=Path('/proc'), self_pid=None):
    """PIDs of running custom controllers that send real motor commands."""
    found = []
    self_pid = os.getpid() if self_pid is None else self_pid
    for entry in proc.iterdir():
        if not entry.name.isdigit() or int(entry.name) == self_pid:
            continue
        try:
            argv = [item.decode(errors='replace') for item in (entry / 'cmdline').read_bytes().split(b'\0') if item]
        except OSError:
            continue
        if not argv or '--nodryrun' not in argv:
            continue
        program = Path(argv[0]).name
        interpreted = program in {'python', 'python3'} or program.startswith('python3.')
        script = Path(argv[1]).name if interpreted and len(argv) > 1 else ''
        if program in CUSTOM_CONTROLLER_PROGRAMS or script in CUSTOM_CONTROLLER_SCRIPTS:
            found.append(int(entry.name))
    return sorted(found)


def check(controller, proc=Path('/proc')):
    """Problems that must stop a start; empty when the selection can run."""
    if controller not in {'official', 'sonic'}:
        return []
    pids = custom_controller_pids(proc)
    if not pids:
        return []
    if controller == 'sonic':
        return ['Custom whole-body controller still has real output: PID ' + ','.join(map(str, pids))]
    return ['自研运控仍在运行（PID ' + ','.join(map(str, pids)) + '），它会释放官方运控并占用全部电机。'
            '请先按原终端的停机流程退出自研运控，再用遥控器让官方运控站立进入行走状态。']


def process_start_time(pid, proc=Path('/proc')):
    """Kernel start time of a process in clock ticks, or None when it is gone."""
    try:
        stat = (proc / str(pid) / 'stat').read_text()
        return int(stat.rpartition(')')[2].split()[19])
    except (OSError, ValueError, IndexError):
        return None


def write(root, controller, end_effector, actuate, owner_pid=None):
    path = selection_path(root)
    path.parent.mkdir(parents=True, exist_ok=True)
    # The start entry replaces itself with the lifecycle owner, keeping this PID.
    # PID plus start time identify that owner, so a file left behind by a reboot
    # or a killed owner is recognisably stale.
    owner_pid = os.getppid() if owner_pid is None else owner_pid
    value = {'controller': controller, 'end_effector': end_effector, 'actuate': bool(actuate),
             'selected_unix_s': round(time.time(), 3), 'owner_pid': owner_pid,
             'owner_start_time': process_start_time(owner_pid)}
    temporary = path.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, sort_keys=True) + '\n', encoding='utf-8')
    os.replace(temporary, path)
    return value


def read(root, proc=Path('/proc')):
    """The live selection, or None when there is none or its owner is gone."""
    try:
        value = json.loads(selection_path(root).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None
    if not isinstance(value, dict) or value.get('controller') not in CONTROLLERS:
        return None
    started = process_start_time(value.get('owner_pid'), proc)
    if started is None or started != value.get('owner_start_time'):
        return None
    return value


def clear(root, owner_pid=None):
    """Remove the selection; with owner_pid, only when that owner wrote it."""
    path = selection_path(root)
    if owner_pid is not None:
        try:
            if json.loads(path.read_text(encoding='utf-8')).get('owner_pid') != owner_pid:
                return
        except (OSError, ValueError):
            return
    for item in (path, path.with_suffix('.json.tmp')):
        try:
            item.unlink()
        except FileNotFoundError:
            pass


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('check', 'write', 'clear', 'show'))
    parser.add_argument('--root', required=True, help='lidar_navigation workspace root')
    parser.add_argument('--controller', choices=CONTROLLERS, default='custom')
    parser.add_argument('--end-effector', choices=END_EFFECTORS, default='rubber_hand')
    parser.add_argument('--actuate', choices=('true', 'false'), default='true')
    args = parser.parse_args(argv)
    if args.action == 'clear':
        clear(args.root)
        return 0
    if args.action == 'show':
        print(json.dumps(read(args.root), ensure_ascii=False, sort_keys=True))
        return 0
    if args.action == 'check':
        problems = check(args.controller)
        for problem in problems:
            print(problem, file=sys.stderr)
        return 1 if problems else 0
    write(args.root, args.controller, args.end_effector, args.actuate == 'true')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
