#!/usr/bin/env python3
"""Stop competing G1 radar stacks before launch; never signal process groups."""
import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import shlex
import signal
import subprocess
import time


RADAR_NODES = {
    'point_lio_enhance_node', 'global_planning', 'forward_path_tracking',
    'mpc_tracking', 'se2_mpc_tracking', 'navigation_bridge_node',
    'navigation_bridge_sdk_node', 'relative_goal_bridge', 'navigation_manager',
    'rog_map_node', 'waypoint_queue',
}
RADAR_LAUNCHES = {
    'g1_navigation_bringup': {'fusion.launch.py', 'bringup.launch.py',
                             'localization.launch.py', 'navigation.launch.py'},
    'navigation_bridge': {'navigation_bridge.launch.py', 'relative_goal_bridge.launch.py'},
    'point_lio_enhance': {'independent_mapping_mid360.launch.py'},
    'mpc_tracking': {'mpc_tracking_launch.py'},
}
RADAR_SERVICE = 'g1-navigation-stack.service'
USER_RADAR_SERVICE = 'astra-lidar-observe.service'
USER_FUSION_SERVICE = 'astra-fusion.service'
FUSION_ENTRY = Path(__file__).resolve().with_name('fusion_control.sh')
# An SSH session may inherit the daemon cgroup; never stop the SSH service.
SESSION_SERVICES = {'ssh.service', 'sshd.service'}


@dataclass(frozen=True)
class Process:
    pid: int
    ppid: int
    start_time: int
    uid: int
    argv: tuple
    state: str = 'S'
    domain: str = '0'
    service: str = None
    split_role: str = ''


def classify(process):
    argv = process.argv
    if not argv or process.state in {'Z', 'X'}:
        return None
    program = Path(argv[0]).name
    # Interpreter entry points are scripts, not arbitrary later arguments such
    # as a shell -c string, grep query or log filename.
    interpreted = program in {'python', 'python3', 'bash', 'sh'} or program.startswith('python3.')
    entry = Path(argv[1]).name if interpreted and len(argv) > 1 else program
    if program in RADAR_NODES or entry in {'navigation_manager', 'waypoint_queue'}:
        return 'radar_node'
    if program in {'component_container', 'component_container_mt'}:
        return 'radar_container' if '__node:=g1_map_components' in argv else None
    if entry == 'g1_stack_supervisor.py':
        return 'radar_supervisor'
    if entry == 'g1_process_lifecycle.py' and '--run-owned' in argv:
        return 'radar_supervisor'
    if entry == 'run_g1_debug.sh':
        mode = argv[2] if entry != program and len(argv) > 2 else (
            argv[1] if entry == program and len(argv) > 1 else 'all')
        return 'radar_wrapper' if mode in {'all', 'passive', 'service', 'localization', 'navigation', 'bridge'} else None
    if entry == 'start_g1_15_observe.sh':
        return 'radar_wrapper'
    if entry == 'fusion_control.sh':
        mode = argv[2] if entry != program and len(argv) > 2 else (
            argv[1] if entry == program and len(argv) > 1 else 'start')
        return 'radar_wrapper' if mode in {'start', 'restart'} else None
    if entry == 'ros2':
        offset = 2 if entry != program else 1
        if len(argv) > offset+2 and argv[offset] == 'launch':
            if argv[offset+2] in RADAR_LAUNCHES.get(argv[offset+1], set()):
                return 'radar_launch'
    return None


def read_process(pid):
    directory = Path('/proc') / str(pid)
    try:
        # comm may contain spaces and parentheses; everything after its last
        # closing parenthesis starts at field 3 (state).
        fields = (directory/'stat').read_text().rpartition(')')[2].split()
        uid = directory.stat().st_uid
        argv = tuple(s.decode(errors='replace') for s in (directory/'cmdline').read_bytes().split(b'\0') if s)
        try:
            environment = dict(s.split(b'=', 1) for s in (directory/'environ').read_bytes().split(b'\0') if b'=' in s)
            split_role = ''
            if environment.get(b'G1_SONIC_SPLIT_MOTION') == b'1':
                split_role = 'motion'
            elif environment.get(b'G1_SONIC_SPLIT_RADAR') == b'1':
                split_role = 'radar'
            domain = environment.get(b'ROS_DOMAIN_ID', environment.get(b'G1_ROS_DOMAIN_ID', b'0')).decode()
            if any(Path(arg).name == 'run_g1_debug.sh' for arg in argv[:2]):
                domain = environment.get(b'G1_ROS_DOMAIN_ID', environment.get(b'ROS_DOMAIN_ID', b'0')).decode()
        except PermissionError:
            # Keep visible argv/owner information instead of hiding a foreign
            # radar merely because Linux protects that user's environment.
            domain = None
            split_role = ''
        service = None
        for line in (directory/'cgroup').read_text().splitlines():
            components = line.split(':', 2)[-1].split('/')
            for component in components:
                if component.endswith('.service') and not component.startswith('user@'):
                    service = component
        return Process(int(pid), int(fields[1]), int(fields[19]), uid, argv, fields[0], domain, service, split_role)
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


def select_targets(processes, current_uid, protected, domain='0', *, radar_only=False):
    targets = {}
    children = {}
    for process in processes.values():
        children.setdefault(process.ppid, []).append(process)
    for pid, process in processes.items():
        role = classify(process)
        if pid in protected or not role:
            continue
        source_domain = process.domain
        if role == 'radar_wrapper' and any(Path(arg).name in {'fusion_control.sh', 'start_g1_15_observe.sh'}
                                           for arg in process.argv[:2]):
            descendants, seen, has_radar = list(children.get(pid, [])), set(), False
            while descendants:
                child = descendants.pop()
                if child.pid in seen:
                    continue
                seen.add(child.pid)
                child_role = classify(child)
                if child_role in {'radar_node', 'radar_container', 'radar_launch', 'radar_supervisor'}:
                    has_radar = True
                descendants.extend(children.get(child.pid, []))
            if not has_radar:
                continue
        if role in {'radar_wrapper', 'radar_supervisor'}:
            descendants, seen, domains = list(children.get(pid, [])), set(), set()
            while descendants:
                child = descendants.pop()
                if child.pid in seen:
                    continue
                seen.add(child.pid)
                child_role = classify(child)
                if child_role and child_role not in {'radar_wrapper', 'radar_supervisor'}:
                    domains.add(child.domain)
                descendants.extend(children.get(child.pid, []))
            if domains:
                if domain in domains and len(domains) > 1:
                    raise RuntimeError('雷达启动器包含多个 ROS 域，取消启动以保留隔离任务。')
                if domain not in domains:
                    continue
                source_domain = domain
        if source_domain is None:
            raise PermissionError('无法确认雷达所属 ROS 域，拒绝并行启动，PID: '+str(pid))
        if source_domain != domain:
            continue
        if process.uid != current_uid:
            raise PermissionError('其他用户的雷达仍在运行，拒绝并行启动，PID: '+str(pid))
        if process.split_role == 'motion' and radar_only:
            continue
        if process.split_role:
            component = 'SONIC 运控' if process.split_role == 'motion' else '雷达导航'
            raise RuntimeError('独立'+component+'终端已在运行，PID: '+str(pid))
        targets[pid] = process
    # Shells can export ROS_DOMAIN_ID after exec; /proc/environ may still hold
    # their initial environment. A recognised wrapper's child is authoritative.
    for process in list(targets.values()):
        parent = processes.get(process.ppid)
        visited = set()
        while parent and parent.pid not in protected and parent.pid not in visited:
            visited.add(parent.pid)
            if parent.uid == current_uid and classify(parent) in {'radar_wrapper', 'radar_supervisor'}:
                targets[parent.pid] = parent
            parent = processes.get(parent.ppid)
    changed = True
    while changed:
        changed = False
        for pid, process in processes.items():
            if (pid not in targets and pid not in protected and process.ppid in targets
                    and process.uid == current_uid and process.state not in {'Z', 'X'}):
                targets[pid] = process
                changed = True
    return targets


def send_signal(process, number):
    current = read_process(process.pid)
    if current and current.start_time == process.start_time and current.uid == process.uid:
        try:
            os.kill(process.pid, number)
        except ProcessLookupError:
            pass


def stop_conflicts(scan, send, clock, sleep, uid, protected, grace=(6, 3, 1),
                   domain='0', announce=print):
    tracked = {}

    def refresh():
        processes = scan()
        targets = select_targets(processes, uid, protected, domain)
        for identity, old in tracked.items():
            current = processes.get(old.pid)
            if (current and current.start_time == old.start_time and current.uid == uid
                    and current.state not in {'Z', 'X'}):
                targets[current.pid] = current
        tracked.update({(p.pid, p.start_time): p for p in targets.values()})
        return targets

    pending = refresh()
    if not pending:
        announce('雷达启动检查：没有其他冲突雷达。')
        return
    announce('正在关闭冲突雷达链路，PID: '+','.join(map(str, sorted(pending))))
    for number, timeout in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL), grace):
        sent = set()
        deadline = clock()+timeout
        while True:
            pending = refresh()
            if not pending:
                # Catch a launcher respawning a child during shutdown.
                sleep(.2)
                if not refresh():
                    announce('冲突雷达已退出，可以启动当前工作区。')
                    return
                pending = refresh()
            for process in pending.values():
                identity = (process.pid, process.start_time)
                # Let the owner relay the first SIGINT normally; do not send
                # duplicate interrupts to every ROS child at the same time.
                if number == signal.SIGINT and process.ppid in pending:
                    continue
                if identity not in sent:
                    send(process, number)
                    if number == signal.SIGINT and process.state in {'T', 't'}:
                        send(process, signal.SIGCONT)
                    sent.add(identity)
            if clock() >= deadline:
                break
            sleep(.1)
    remaining = refresh()
    if remaining:
        raise RuntimeError('冲突雷达未能退出，取消本次启动。PID: '+','.join(map(str, sorted(remaining))))


def service_properties():
    result = subprocess.run(['systemctl', 'show', RADAR_SERVICE, '--no-pager',
        '--property=LoadState,ActiveState,SubState,User,Environment,ExecStart,MainPID'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=5, text=True)
    properties = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
    if result.returncode and properties.get('LoadState') != 'not-found':
        raise RuntimeError('无法检查雷达自启服务，取消启动以避免后台重启冲突。')
    return properties


def account_name():
    import pwd
    return pwd.getpwuid(os.getuid()).pw_name


def user_service_properties(service=USER_RADAR_SERVICE):
    result = subprocess.run(['systemctl', '--user', 'show', service, '--no-pager',
        '--property=LoadState,ActiveState,SubState,User,Environment,ExecStart,MainPID'],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=5, text=True)
    properties = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
    if result.returncode and properties.get('LoadState') != 'not-found':
        raise RuntimeError('无法检查雷达服务 '+service+'，取消本次启动。')
    return properties


def fusion_service_properties():
    return user_service_properties(USER_FUSION_SERVICE)


def service_entry_matches(properties, entries, *, exact=False, modes=()):
    # Inspect the executable/script slot, never a shell command string or an
    # unrelated argument that happens to mention a navigation script.
    raw = properties.get('ExecStart', '')
    if 'argv[]=' in raw:
        raw = raw.split('argv[]=', 1)[1].split(' ;', 1)[0]
    try:
        argv = shlex.split(raw)
    except ValueError:
        return False
    if not argv:
        return False
    program = Path(argv[0]).name
    interpreted = program in {'python', 'python3', 'bash', 'sh'} or program.startswith('python3.')
    entry = argv[1] if interpreted and len(argv) > 1 else argv[0]
    if modes:
        offset = 2 if interpreted else 1
        if len(argv) <= offset or argv[offset] not in modes:
            return False
    if exact:
        return Path(entry).is_absolute() and any(Path(entry).resolve() == Path(path).resolve() for path in entries)
    return any(entry.endswith(suffix) for suffix in entries)


def plan_managed_services(targets, domain='0', protected=(), *, radar_only=False):
    """Validate service ownership without stopping anything."""
    services = {p.service for p in targets.values() if p.service} - SESSION_SERVICES
    unknown = services - {RADAR_SERVICE, USER_RADAR_SERVICE, USER_FUSION_SERVICE}
    if unknown:
        raise RuntimeError('雷达属于未识别的服务 '+','.join(sorted(unknown))+'，取消启动以保留其他程序。')
    plans = []
    for service, user, read_properties, entries in (
            (RADAR_SERVICE, False, service_properties,
             ('/scripts/run_g1_debug.sh', '/scripts/g1_stack_supervisor.py')),
            (USER_RADAR_SERVICE, True, user_service_properties,
             ('/scripts/start_g1_15_observe.sh', '/scripts/fusion_control.sh', '/scripts/g1_process_lifecycle.py')),
            (USER_FUSION_SERVICE, True, fusion_service_properties, (FUSION_ENTRY,))):
        properties = read_properties()
        active = (properties.get('LoadState') == 'loaded' and properties.get('ActiveState') in
                  {'active', 'activating', 'reloading', 'deactivating'})
        if not active:
            continue
        main_pid = int(properties.get('MainPID') or '0')
        if main_pid in protected:
            continue  # This service is starting the new instance itself.
        environment = dict(value.split('=', 1) for value in shlex.split(properties.get('Environment', '')) if '=' in value)
        service_domain = environment.get('G1_ROS_DOMAIN_ID', environment.get('ROS_DOMAIN_ID', '0'))
        main_process = read_process(main_pid) if main_pid else None
        if radar_only and main_process and main_process.split_role == 'motion':
            continue
        if main_process and main_process.domain is not None:
            service_domain = main_process.domain
        if service_domain != domain:
            if service in services:
                raise RuntimeError('雷达服务的 ROS 域与子进程不一致，取消本次启动。')
            continue
        owner = properties.get('User', '')
        allowed_owners = {account_name(), str(os.getuid())} | ({''} if user else set())
        if owner not in allowed_owners or (main_process and main_process.uid != os.getuid()):
            raise RuntimeError('雷达自启服务属于其他账户，取消本次启动。')
        fusion = service == USER_FUSION_SERVICE
        if not service_entry_matches(properties, entries, exact=fusion,
                                     modes=('start', 'restart') if fusion else ()):
            raise RuntimeError('同名服务并非已识别的雷达服务，取消本次启动。')
        plans.append((service, user, read_properties))
    return plans


def stop_managed_services(targets, domain='0', protected=()):
    # Validate every service before stopping any of them. Stop the manager first
    # so a Restart=always policy cannot race the process cleanup below.
    for service, user, read_properties in plan_managed_services(targets, domain, protected):
        command = ['systemctl', *(['--user'] if user else []), '--no-ask-password', 'stop', service]
        result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=25)
        if result.returncode and not user:
            result = subprocess.run(['sudo', '-n', *command], stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, timeout=25)
        if result.returncode:
            raise RuntimeError('无法停止雷达服务 '+service+'，取消本次启动。')
        if read_properties().get('ActiveState') not in {'inactive', 'failed'}:
            raise RuntimeError('雷达服务尚未停止，取消本次启动。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--check-only', action='store_true', help='只列出冲突进程，不发送信号')
    action.add_argument('--check-split-radar', action='store_true', help='检查独立雷达所需的节点与服务是否空闲')
    args = parser.parse_args()
    processes = scan_processes()
    protected = {os.getpid()}
    current = processes.get(os.getpid())
    while current and current.ppid not in protected:
        protected.add(current.ppid)
        current = processes.get(current.ppid)
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    try:
        targets = select_targets(processes, os.getuid(), protected, domain, radar_only=args.check_split_radar)
        if args.check_split_radar:
            services = plan_managed_services(targets, domain, protected, radar_only=True)
            if targets or services:
                conflicts = [name for name, _, _ in services] + ['PID '+str(pid) for pid in sorted(targets)]
                raise RuntimeError('已有雷达导航或运动桥，请先退出原实例。'+'，'.join(conflicts))
            return
        if args.check_only:
            for service, _, _ in plan_managed_services(targets, domain, protected):
                print('service=%s takeover=validated' % service)
            for process in targets.values():
                print('PID=%d domain=%s role=%s' % (process.pid, process.domain, classify(process) or 'radar_child'))
            return
        stop_managed_services(targets, domain, protected)
        stop_conflicts(scan_processes, send_signal, time.monotonic, time.sleep,
                       os.getuid(), protected, domain=domain)
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        parser.exit(1, str(error)+'\n')


if __name__ == '__main__':
    main()
