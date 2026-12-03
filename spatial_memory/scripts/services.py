#!/usr/bin/env python3
"""Internal read-only services owned by the existing Astra navigation entries.

Navigation starts call ensure. Ending a navigation terminal preserves geometry;
only robot_stack's explicit stop ends these units. No motor entry is invoked.
"""
import argparse
from contextlib import ExitStack
import fcntl
import importlib.util
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
UNITS = {'memory': 'astra-spatial-memory', 'body': 'astra-spatial-body',
         'lio': 'astra-spatial-lio', 'mid360s': 'astra-mid360s',
         'tools': 'robot-navigation-bridge'}
# These units are already installed on G1 #15. Only their exact sensing and
# lidar-backend commands are eligible for a split-radar start.
INSTALLED_COMMANDS = {
    'mid360s': ('lidar_navigation/scripts/start_g1_15_mid360s.sh',),
    'tools': ('vln_demo/run_codex.sh', '--backend', 'lidar', '--bridge-only'),
}
PROCESSES = {'memory': {'spatial_memory_node', 'spatial_scene_bridge', 'spatial_scene_bridge.py'},
             'body': {'g1_body_model', 'g1_body_model.py'}}


def call(*args, **kwargs):
    return subprocess.run(list(args), check=True, text=True, **kwargs)


def board_check():
    serial = Path('/proc/device-tree/serial-number').read_bytes().rstrip(b'\0').decode()
    if serial != '1421426022480':
        raise RuntimeError('Spatial configuration belongs to G1 #15; other boards are unchanged.')


def unit_properties(role):
    result = call('systemctl', '--user', 'show', UNITS[role],
                  '-p', 'ActiveState', '-p', 'LoadState', '-p', 'ExecStart',
                  '-p', 'MainPID', '-p', 'SubState', '-p', 'ExecMainStatus', '-p', 'Environment',
                  stdout=subprocess.PIPE).stdout
    return dict(line.split('=', 1) for line in result.splitlines() if '=' in line)


def verify_unit_owner(role, properties):
    command = properties.get('ExecStart', '')
    if role in INSTALLED_COMMANDS:
        entry, *args = INSTALLED_COMMANDS[role]
        raw = command.partition('argv[]=')[2].partition(' ;')[0]
        argv = shlex.split(raw)
        if (properties.get('LoadState') != 'loaded' or len(argv) < 2 or
                argv[0] not in ('/bin/bash', '/usr/bin/bash') or
                Path(argv[1]).resolve() != ROOT / entry or argv[2:] != args):
            raise RuntimeError('Missing or unexpected installed unit command: ' + UNITS[role])
        return
    if command and str(ROOT) + '/' not in command:
        raise RuntimeError('Unit name is owned by another checkout: ' + UNITS[role])


def conflicting_processes(role):
    result = []
    for directory in Path('/proc').iterdir():
        if not directory.name.isdigit():
            continue
        try:
            args = (directory / 'cmdline').read_bytes().split(b'\0')
            if any(Path(arg.decode(errors='replace')).name in PROCESSES[role] for arg in args if arg):
                result.append(int(directory.name))
        except (OSError, ValueError):
            continue
    return result


def preflight(role):
    props = unit_properties(role)
    verify_unit_owner(role, props)
    if role in INSTALLED_COMMANDS:
        environment = dict(item.split('=', 1) for item in shlex.split(props.get('Environment', '')) if '=' in item)
        domain = environment.get('ROS_DOMAIN_ID', '0')
        radar_domain = os.environ.get('ROS_DOMAIN_ID', '0')
        if domain != radar_domain:
            raise RuntimeError('{} uses ROS_DOMAIN_ID={}, radar uses {}'.format(UNITS[role], domain, radar_domain))
        if role == 'mid360s' and props.get('ActiveState') not in ('active', 'activating'):
            # The driver wrapper holds this flock across exec. Catch a manual
            # driver before starting a Restart=always service against it.
            with Path('/tmp/g1-15-mid360s.lock').open('a') as lock:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    raise RuntimeError('Mid360s driver already has an independent owner.')
        return
    if props.get('ActiveState') in ('active', 'activating'):
        return
    conflicts = conflicting_processes(role)
    if conflicts:
        raise RuntimeError('Existing ' + role + ' process has another owner: ' + str(conflicts))
    executable = 'spatial_memory_node' if role == 'memory' else 'g1_body_model'
    target = ROOT / 'spatial_memory/install/g1_spatial_memory/lib/g1_spatial_memory' / executable
    if not target.is_file():
        raise RuntimeError('Build spatial_memory first; missing ' + str(target))


def ensure_unit(role):
    props = unit_properties(role)
    verify_unit_owner(role, props)
    if props.get('ActiveState') == 'active':
        return False
    if props.get('ActiveState') == 'activating':
        # Join the existing start job, including the tool bridge readiness probe.
        call('systemctl', '--user', 'start', UNITS[role])
        return False
    # Loaded transient units can remain after a stop, including runtime overrides
    # migrated from the old entry. Reuse their verified command instead of racing
    # systemd-run for the same name.
    if props.get('LoadState') == 'loaded':
        try:
            call('systemctl', '--user', 'start', UNITS[role])
        except subprocess.CalledProcessError:
            # Installed units can enter auto-restart even after start fails.
            # Cancel this request before unwinding earlier newly started units.
            if role in INSTALLED_COMMANDS:
                stop_unit(role)
            raise
    else:
        call('systemd-run', '--user', '--collect', '--unit=' + UNITS[role],
             '--property=Restart=no', '--property=KillSignal=SIGINT',
             '--property=TimeoutStopSec=25', '/usr/bin/python3', str(Path(__file__).resolve()), 'run-' + role)
    return True


def stop_unit(role):
    props = unit_properties(role)
    verify_unit_owner(role, props)
    if props.get('ActiveState') in ('active', 'activating', 'deactivating'):
        call('systemctl', '--user', 'stop', UNITS[role])


def ensure(radar=False):
    # LIO belongs exclusively to the navigation launch. Body and memory
    # subscribe to its output and may remain alive across navigation restarts.
    roles = ('mid360s', 'tools', 'body', 'memory') if radar else ('body', 'memory')
    for role in roles:
        preflight(role)
    created = []
    with ExitStack() as rollback:
        for role in roles:
            if ensure_unit(role):
                created.append(role)
                rollback.callback(stop_unit, role)
        rollback.pop_all()
    print(json.dumps({'spatial': 'start_requested' if radar else 'running', 'map_preserved': 'memory' not in created,
                      'body_preserved': 'body' not in created}))


def check_observer_reuse():
    """Validate an observation tree beside the existing owned LIO; signal nothing."""
    props = unit_properties('lio')
    verify_unit_owner('lio', props)
    if props.get('ActiveState') != 'active':
        raise RuntimeError('Owned localization is not active.')
    guard_path = ROOT / 'lidar_navigation/scripts/radar_process_guard.py'
    spec = importlib.util.spec_from_file_location('astra_spatial_radar_guard', guard_path)
    guard = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = guard
    spec.loader.exec_module(guard)
    processes = guard.scan_processes()
    current = processes.get(os.getpid())
    protected = {os.getpid()}
    while current and current.ppid not in protected:
        protected.add(current.ppid)
        current = processes.get(current.ppid)
    lio_pid = int(props.get('MainPID') or 0)
    lio = processes.get(lio_pid)
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    if (not lio or lio.uid != os.getuid() or lio.domain != domain or
            not lio.argv or Path(lio.argv[0]).name != 'point_lio_enhance_node'):
        raise RuntimeError('Owned localization identity or ROS domain does not match.')
    protected.add(lio_pid)
    targets = guard.select_targets(processes, os.getuid(), protected, domain)
    plans = guard.plan_managed_services(targets, domain, protected)
    if targets or plans:
        raise RuntimeError('Another observation/navigation owner exists; preserve it and stop this start.')
    print('Reusing owned localization PID ' + str(lio_pid) + '; observation nodes will start separately.')


def run_role(role):
    # Commands use fixed operation names. Paths are shell-quoted, and stdin/stdout
    # stay intact for the MCP transport. No status chatter is printed for stdio.
    prefix = 'set -e; source ' + shlex.quote(str(ROOT / 'spatial_memory/env.sh')) + '; '
    lib = ROOT / 'spatial_memory/install/g1_spatial_memory/lib/g1_spatial_memory'
    if role == 'mcp':
        command = ['exec', '/usr/bin/python3', str(lib / 'spatial_memory_mcp')]
    else:
        prefix += 'source ' + shlex.quote(str(ROOT / 'cpu_scheduler/enroll.sh')) + '; '
        prefix += 'astra_cpu_enroll ' + ('radar' if role == 'lio' else 'background') + '; '
        if role == 'memory':
            command = ['exec', 'ros2', 'launch', 'g1_spatial_memory', 'memory.launch.py',
                       'params:=' + os.environ.get('G1_SPATIAL_PARAMS', str(ROOT / 'spatial_memory/config/memory.yaml')),
                       'body:=false', 'web_bridge:=true']
        elif role == 'body':
            command = ['exec', '/usr/bin/python3', str(lib / 'g1_body_model')]
        elif role == 'lio':
            # Existing localization-only unit is kept restartable during migration.
            # New navigation runs use the original fusion/SONIC entries, never this
            # recovery implementation as a second localization owner.
            locks = Path.home() / '.cache/g1-debug-locks'
            runtime = ROOT / '.runtime/spatial-lio'
            locks.mkdir(parents=True, exist_ok=True)
            runtime.mkdir(parents=True, exist_ok=True)
            prefix += 'exec 14>' + shlex.quote(str(locks / 'localization.lock')) + '; flock -n 14; '
            prefix += 'cd ' + shlex.quote(str(runtime)) + '; '
            lio = ROOT / 'lidar_navigation/install/point_lio_enhance'
            command = ['exec', str(lio / 'lib/point_lio_enhance/point_lio_enhance_node'),
                       '--ros-args', '--params-file', str(lio / 'share/point_lio_enhance/config/g1_lio.yaml')]
        else:
            raise ValueError(role)
    os.execv('/bin/bash', ['/bin/bash', '-c', prefix + shlex.join(command)])


def status():
    for role in UNITS:
        props = unit_properties(role)
        props.pop('ExecStart', None)
        props.pop('Environment', None)
        print(UNITS[role] + ': ' + json.dumps(props))
    for name in ('scene', 'task'):
        try:
            nonce = None
            if name == 'scene':
                url = 'http://127.0.0.1:18765/api/spatial-memory/snapshot'
            else:
                sys.path.insert(0, str(ROOT / 'spatial_memory/install/g1_spatial_memory/lib/g1_spatial_memory'))
                from task_tool_api import task_endpoint
                endpoint, nonce = task_endpoint()
                url = endpoint + '/health'
            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
            with opener.open(url, timeout=2) as response:
                value = json.load(response)
            if name == 'task' and (value.get('service') != 'g1-spatial-task' or
                                   (nonce is not None and value.get('instance_nonce') != nonce)):
                raise ValueError('task_instance_changed')
            if name == 'scene':
                value = {key: value[key] for key in ('session', 'frame', 'status', 'stored_points') if key in value}
            print(name + ': ' + json.dumps(value))
        except (OSError, ValueError, ImportError) as error:
            print(name + ': unavailable: ' + str(error))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['ensure', 'ensure-radar', 'stop', 'status', 'body-reload', 'mcp', 'check-observer',
                                         'run-memory', 'run-body', 'run-lio'])
    args = parser.parse_args()
    if args.action == 'status':
        status()
        return
    board_check()
    if args.action == 'check-observer':
        check_observer_reuse()
        return
    if args.action == 'mcp' or args.action.startswith('run-'):
        run_role(args.action[4:] if args.action.startswith('run-') else args.action)
        return
    lock_dir = Path.home() / '.cache/g1-debug-locks'
    lock_dir.mkdir(parents=True, exist_ok=True)
    with (lock_dir / 'spatial-services.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if args.action in ('ensure', 'ensure-radar'):
            ensure(radar=args.action == 'ensure-radar')
        elif args.action == 'body-reload':
            stop_unit('body')
            preflight('body')
            ensure_unit('body')
        elif args.action == 'stop':
            for role in ('memory', 'body', 'lio'):
                stop_unit(role)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        print(str(error), file=sys.stderr)
        sys.exit(1)
