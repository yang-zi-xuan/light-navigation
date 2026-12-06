#!/usr/bin/env python3
"""Replace verified sensor_hub collectors without touching shared camera owners."""
import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import time


NODES = frozenset({
    'phone_camera_node', 'phone_gps_node', 'phone_navigation_node', 'g1_node',
    'realsense_node', 'odometry_node', 'pocket3_node', 'pocket4_node',
    'buffer_manager', 'lifecycle_node', 'supervisor_node',
})
PHONE_NODES = frozenset({'phone_camera_node', 'phone_gps_node', 'phone_navigation_node'})
POCKETS = frozenset({'pocket3', 'pocket4'})
SERVICES = ('astra-sensors.service', 'astra-phone-sensors.service')
ACTIVE = {'active', 'activating', 'reloading', 'deactivating'}
REPO_ROOT = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class Process:
    pid: int
    ppid: int
    start_time: int
    uid: int
    argv: tuple
    state: str = 'S'
    domain: str = '0'
    user_service: str = None
    fusion_pocket_root: str = ''
    cwd: str = ''
    phone_capture_root: str = ''


def normalized_domain(value):
    if not re.fullmatch(r'[0-9]{1,3}', str(value)) or int(value) > 232:
        raise ValueError('ROS domain must be between 0 and 232')
    return str(int(value))


def entrypoint(argv):
    if not argv:
        return '', ()
    program = Path(argv[0]).name
    interpreted = program in {'python', 'python3', 'bash', 'sh'} or program.startswith('python3.')
    if interpreted:
        return (argv[1], argv[2:]) if len(argv) > 1 else ('', ())
    return argv[0], argv[1:]


def phone_capture_source(environment):
    """Existing launcher/reader tags survive even after the ROS parent exits."""
    root = str(REPO_ROOT)
    server = str(REPO_ROOT / 'phone_camera/bin/scrcpy-server')
    if (environment.get(b'SENSOR_HUB_REPO_ROOT') == root.encode() and
            environment.get(b'SCRCPY_SERVER_PATH') == server.encode()):
        return root
    return ''


def is_owned_phone_capture(process):
    if process.phone_capture_root != str(REPO_ROOT):
        return False
    entry, args = entrypoint(process.argv)
    name = Path(entry).name

    def camera_fifo(value):
        path = Path(value)
        return (path.is_absolute() and path.name == 'camera.mkv' and
                path.parent.name.startswith('scrcpy-camera-') and
                len(path.parent.name) > len('scrcpy-camera-'))

    if entry == str(REPO_ROOT / 'phone_camera/bin/scrcpy'):
        return '--video-source=camera' in args and any(
            camera_fifo(value[len('--record='):]) for value in args if value.startswith('--record='))
    if name == 'gst-launch-1.0':
        return all(value in args for value in ('filesrc', 'fdsink', 'fd=1')) and any(
            camera_fifo(value[len('location='):]) for value in args if value.startswith('location='))
    if name == 'adb' and 'shell' in args:
        shell = args.index('shell')
        return (args[shell + 1:shell + 5] == (
            'CLASSPATH=/data/local/tmp/scrcpy-server.jar', 'app_process', '/',
            'com.genymobile.scrcpy.Server') and 'video_source=camera' in args[shell + 5:])
    return False


def classify(process):
    if process.state in {'Z', 'X'}:
        return None
    entry, args = entrypoint(process.argv)
    name = Path(entry).name
    if name == 'ros2' and args[:3] == ('launch', 'sensor_hub', 'sensor_hub.launch.py'):
        return 'launch'
    # Require the installed package path, not just a common process basename.
    if name in NODES and Path(entry).parts[-3:-1] == ('lib', 'sensor_hub'):
        return 'phone' if name in PHONE_NODES else 'node'
    if entry == '-m' and args and args[0].startswith('sensor_hub.'):
        name = args[0].split('.', 1)[1]
        if name in NODES:
            return 'phone' if name in PHONE_NODES else 'node'
    # A crashed node can leave scrcpy, its adb shell, or the FIFO decoder orphaned.
    # Require both this checkout's inherited tags and the exact camera command.
    if is_owned_phone_capture(process):
        return 'phone_driver'
    # Do not select waiting startup shells, independent recorders, or cameras.
    return None


def pocket_node(process):
    if classify(process) != 'node':
        return None
    entry, args = entrypoint(process.argv)
    name = Path(entry).name if entry != '-m' else args[0].split('.', 1)[1]
    camera, suffix = name.rsplit('_', 1)
    return camera if suffix == 'node' and camera in POCKETS else None


def fusion_selection(process):
    """Read reserved cameras even before launch starts or during its backoff."""
    if process.state in {'Z', 'X'}:
        return '', set()
    entry, args = entrypoint(process.argv)
    if Path(entry).name != 'g1_process_lifecycle.py' or '--run-owned' not in args or '--' not in args:
        return '', set()
    begin = args.index('--run-owned')
    split = args.index('--')
    if begin + 1 >= split or args[split + 1:split + 5] != (
            'ros2', 'launch', 'g1_navigation_bringup', 'fusion.launch.py'):
        return '', set()
    root = str(Path(args[begin + 1]).resolve())
    if Path(entry).resolve() != Path(root) / 'scripts/g1_process_lifecycle.py':
        return '', set()
    cameras = {camera for camera in POCKETS
               if any(value.startswith(camera + '_config:=') and value.split(':=', 1)[1]
                      for value in args[split + 5:])}
    return root, cameras


def configured_pockets(path):
    from sensor_hub.config import active_streams, load_yaml

    config = load_yaml(path)
    streams = active_streams(config)
    drivers = config.get('drivers', {})
    return {camera for camera in POCKETS if drivers.get(camera, {}).get('enabled', True)
            and ('streams' not in config or any(stream.startswith(camera + '_') for stream in streams))}


def check_fusion_start(processes, domain, root, selected):
    """Only report conflicts; the existing radar owner handles its own takeover."""
    for process in processes.values():
        if process.domain not in {None, domain}:
            continue
        owner_root, reserved = fusion_selection(process)
        if owner_root and owner_root != root and selected & reserved:
            raise RuntimeError('所选 Pocket 已由其他融合实例采集，PID: ' + str(process.pid))
        if process.fusion_pocket_root == root:
            continue
        if pocket_node(process) in selected:
            raise RuntimeError('所选 Pocket 已有采集进程，请先停止原采集，PID: ' + str(process.pid))
        if classify(process) != 'launch':
            continue
        _, args = entrypoint(process.argv)
        if 'external_pockets:=true' in args:
            continue
        config = next((value[8:] for value in reversed(args) if value.startswith('config:=')), '')
        try:
            path = Path(process.cwd) / (config or 'sensor_hub/config/sensors.yaml')
            active = configured_pockets(path)
        except (OSError, ValueError) as exc:
            raise RuntimeError('无法检查同域采集的 Pocket 配置，PID: ' + str(process.pid)) from exc
        if selected & active:
            raise RuntimeError('同域旧采集已选择同款 Pocket，请先停止原采集，PID: ' + str(process.pid))


def check_collection_start(processes, domain, config):
    reserved = set()
    for process in processes.values():
        if process.domain not in {None, domain}:
            continue
        reserved.update(fusion_selection(process)[1])
        camera = pocket_node(process)
        if camera and (process.fusion_pocket_root or process.user_service == 'astra-pocket.service'):
            reserved.add(camera)
    if reserved:
        conflict = reserved & configured_pockets(config)
        if conflict:
            raise RuntimeError('Pocket 已由其他入口采集，请使用手机单采入口或先停止原入口：'
                               + ', '.join(sorted(conflict)))


def is_phone_driver(process):
    name = Path(entrypoint(process.argv)[0]).name
    return (name in {'scrcpy', 'gst-launch-1.0'} or
            (name == 'adb' and 'shell' in process.argv))


def user_service_from_cgroup(text):
    for line in text.splitlines():
        components = line.split(':', 2)[-1].split('/')
        for index, component in enumerate(components):
            if re.fullmatch(r'user@[0-9]+\.service', component):
                units = [part for part in components[index + 1:] if part.endswith('.service')]
                if units:
                    return units[-1]
    return None


def read_process(pid):
    directory = Path('/proc') / str(pid)
    try:
        fields = (directory / 'stat').read_text().rpartition(')')[2].split()
        argv = tuple(part.decode(errors='replace') for part in
                     (directory / 'cmdline').read_bytes().split(b'\0') if part)
        try:
            environment = dict(part.split(b'=', 1) for part in
                               (directory / 'environ').read_bytes().split(b'\0') if b'=' in part)
            domain = normalized_domain(environment.get(b'ROS_DOMAIN_ID', b'0').decode())
            token = environment.get(b'G1_PROCESS_OWNER', b'')
            fusion_pocket_root = (environment.get(b'G1_FUSION_POCKET_ROOT', b'').decode()
                                  if re.fullmatch(b'[0-9a-f]{32}', token) else '')
            phone_capture_root = phone_capture_source(environment)
        except (PermissionError, ValueError, UnicodeError):
            domain = None
            fusion_pocket_root = ''
            phone_capture_root = ''
        try:
            cwd = os.readlink(directory / 'cwd')
        except OSError:
            cwd = ''
        return Process(int(pid), int(fields[1]), int(fields[19]), directory.stat().st_uid,
                       argv, fields[0], domain,
                       user_service_from_cgroup((directory / 'cgroup').read_text()),
                       fusion_pocket_root, cwd, phone_capture_root)
    except (OSError, ValueError, IndexError):
        return None


def scan_processes():
    processes = {}
    for entry in Path('/proc').iterdir():
        if entry.name.isdigit():
            process = read_process(int(entry.name))
            if process is not None:
                processes[process.pid] = process
    return processes


def select_targets(processes, uid, protected, domain):
    domain = normalized_domain(domain)
    selected = {}
    children = {}
    for process in processes.values():
        children.setdefault(process.ppid, []).append(process)
    for pid, process in processes.items():
        role = classify(process)
        if not role or pid in protected:
            continue
        if (process.fusion_pocket_root or process.user_service == 'astra-pocket.service') and pocket_node(process):
            continue
        source_domain = process.domain
        if role == 'launch':
            pending, seen, domains = list(children.get(pid, [])), set(), set()
            while pending:
                child = pending.pop()
                if child.pid in seen:
                    continue
                seen.add(child.pid)
                if classify(child):
                    domains.add(child.domain)
                pending.extend(children.get(child.pid, []))
            if domains:
                if None in domains or (domain in domains and len(domains) > 1):
                    raise RuntimeError('采集启动器包含不明或多个 ROS domain，取消本次启动。')
                if domain not in domains:
                    continue
                source_domain = domain
        if source_domain is None:
            raise RuntimeError('无法确认采集进程的 ROS domain，PID: ' + str(pid))
        if source_domain != domain:
            continue
        if process.uid != uid:
            raise RuntimeError('同一 ROS domain 的采集属于其他用户，PID: ' + str(pid))
        if process.user_service and process.user_service not in SERVICES:
            raise RuntimeError('采集由未识别的用户服务监管，需先停止该服务: ' + process.user_service)
        selected[pid] = process
    # Only the phone capture subprocesses are descendants we may terminate.
    # A shared D435 daemon may remain in the old service's cgroup and must live.
    pending = [item for item in selected.values() if classify(item) == 'phone']
    while pending:
        parent = pending.pop()
        for child in children.get(parent.pid, []):
            if (child.pid not in selected and child.pid not in protected and
                    child.uid == uid and child.state not in {'Z', 'X'} and is_phone_driver(child)):
                selected[child.pid] = child
                pending.append(child)
    return selected


def send_signal(process, number):
    current = read_process(process.pid)
    if current and current.start_time == process.start_time and current.uid == process.uid:
        try:
            os.kill(process.pid, number)
        except ProcessLookupError:
            pass


def stop_conflicts(scan, send, clock, sleep, uid, protected, domain,
                   grace=(8, 3, 1), announce=print, initial_targets=()):
    tracked = {(item.pid, item.start_time): item for item in initial_targets}

    def refresh():
        processes = scan()
        targets = select_targets(processes, uid, protected, domain)
        for old in tracked.values():
            current = processes.get(old.pid)
            if (current and current.start_time == old.start_time and current.uid == uid
                    and current.state not in {'Z', 'X'}):
                targets[current.pid] = current
        tracked.update({(item.pid, item.start_time): item for item in targets.values()})
        return targets

    pending = refresh()
    if not pending:
        announce('手机采集启动检查：没有同域旧采集进程。')
        return
    announce('正在关闭同域旧采集，PID: ' + ','.join(map(str, sorted(pending))))
    for number, timeout in zip((signal.SIGINT, signal.SIGTERM, signal.SIGKILL), grace):
        deadline, sent = clock() + timeout, set()
        while True:
            pending = refresh()
            if not pending:
                sleep(.2)
                if not refresh():
                    announce('旧采集已退出。')
                    return
                pending = refresh()
            for process in pending.values():
                if number == signal.SIGINT and process.ppid in pending:
                    continue
                identity = (process.pid, process.start_time)
                if identity not in sent:
                    send(process, number)
                    if process.state in {'T', 't'}:
                        send(process, signal.SIGCONT)
                    sent.add(identity)
            if clock() >= deadline:
                break
            sleep(.1)
    remaining = refresh()
    if remaining:
        raise RuntimeError('旧采集尚未退出，取消启动。PID: ' + ','.join(map(str, sorted(remaining))))


def service_properties(name):
    result = subprocess.run(['systemctl', '--user', 'show', name, '--no-pager',
                             '--property=LoadState,ActiveState,MainPID,ExecStart,Environment,KillMode'],
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=5)
    properties = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
    if result.returncode and properties.get('LoadState') != 'not-found':
        raise RuntimeError('无法检查采集服务 ' + name + '，取消本次启动。')
    return properties


def validate_service(name, properties, processes, protected, domain):
    if properties.get('ActiveState') not in ACTIVE:
        return False
    main_pid = int(properties.get('MainPID') or '0')
    if main_pid in protected:
        return False
    process = processes.get(main_pid)
    environment = dict(part.split('=', 1) for part in
                       shlex.split(properties.get('Environment', '')) if '=' in part)
    source_domain = normalized_domain(environment.get('ROS_DOMAIN_ID', '0'))
    if process is not None:
        if process.domain is None:
            raise RuntimeError('无法确认采集服务的 ROS domain: ' + name)
        source_domain = process.domain
    if source_domain != domain:
        return False
    command = re.search(r'argv\[\]=(.*?)\s*;', properties.get('ExecStart', ''))
    argv = tuple(shlex.split(command.group(1))) if command else ()
    entry = Path(entrypoint(argv)[0]).name
    if entry not in {'run_phone_sensors.sh', 'run_g1_15_sensors.sh', 'start_sensor_hub.sh'}:
        raise RuntimeError('同名服务并非已识别的采集入口: ' + name)
    if entry != 'run_phone_sensors.sh' and properties.get('KillMode') != 'process':
        raise RuntimeError('采集服务未隔离共享相机进程，取消自动关闭: ' + name)
    return True


def stop_services(processes, protected, domain):
    # Check every service before the first stop, including auto-restart backoff.
    names = [name for name in SERVICES if validate_service(
        name, service_properties(name), processes, protected, domain)]
    for name in names:
        if not validate_service(name, service_properties(name), scan_processes(), protected, domain):
            continue
        print('正在关闭后台采集服务：' + name, flush=True)
        subprocess.run(['systemctl', '--user', '--no-ask-password', 'stop', name],
                       check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=35)
        if service_properties(name).get('ActiveState') not in {'inactive', 'failed'}:
            raise RuntimeError('采集服务尚未停止: ' + name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', required=True, type=normalized_domain)
    parser.add_argument('--config')
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--check-fusion', nargs='+', metavar='ROOT_OR_POCKET')
    parser.add_argument('--external-pockets', action='store_true')
    parser.add_argument('--run-pocket', choices=sorted(POCKETS))
    args = parser.parse_args()
    try:
        if args.run_pocket:
            import fcntl
            from ament_index_python.packages import get_package_prefix
            if not args.config:
                parser.error('--run-pocket requires --config')
            runtime = Path(os.environ.get('XDG_RUNTIME_DIR', '/tmp')) / ('sensor-hub-' + str(os.getuid()))
            runtime.mkdir(mode=0o700, exist_ok=True)
            with (runtime / ('start-' + args.domain + '.lock')).open('a') as transition:
                fcntl.flock(transition, fcntl.LOCK_EX)
                try:
                    check_fusion_start(scan_processes(), args.domain, None, {args.run_pocket})
                except RuntimeError as error:
                    parser.exit(73, str(error) + '\n')
                executable = Path(get_package_prefix('sensor_hub')) / 'lib/sensor_hub' / (args.run_pocket + '_node')
                os.execv(str(executable), [str(executable), '--config', args.config])
        processes = scan_processes()
        if args.check_fusion:
            root, *selected = args.check_fusion
            if not selected or not set(selected) <= POCKETS:
                parser.error('--check-fusion requires a workspace and pocket3 and/or pocket4')
            check_fusion_start(processes, args.domain, str(Path(root).resolve()), set(selected))
            return
        if args.config and not args.external_pockets:
            check_collection_start(processes, args.domain, args.config)
        if args.check_only:
            return
        protected = {os.getpid()}
        process = processes.get(os.getpid())
        while process is not None and process.ppid not in protected:
            protected.add(process.ppid)
            process = processes.get(process.ppid)
        targets = select_targets(processes, os.getuid(), protected, args.domain)
        stop_services(processes, protected, args.domain)
        stop_conflicts(scan_processes, send_signal, time.monotonic, time.sleep,
                       os.getuid(), protected, args.domain, initial_targets=targets.values())
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        parser.exit(1, str(error) + '\n')


if __name__ == '__main__':
    main()
