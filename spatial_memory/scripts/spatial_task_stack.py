"""Manage the workstation spatial task service and its two loopback SSH forwards.

Only child processes created by this supervisor are stopped. ROS, LIO, the
robot's point pool and actuator services have separate lifetimes.
"""
import argparse
import contextlib
import json
import os
from pathlib import Path
import signal
import shlex
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
import uuid


WORKSPACE = Path(__file__).resolve().parents[1]
AUTOSTART_NAME = 'G1SpatialTasks'
AUTOSTART_KEY = r'Software\Microsoft\Windows\CurrentVersion\Run'


class OwnerLock:
    def __init__(self, directory):
        directory.mkdir(parents=True, exist_ok=True)
        self.file = (directory / 'owner.lock').open('a+b')
        # Windows byte-range locks also reject reads from a locked byte. Inspect
        # the file size without reading that byte before attempting ownership.
        if os.fstat(self.file.fileno()).st_size == 0:
            self.file.write(b'0')
            self.file.flush()
        self.file.seek(0)
        try:
            if os.name == 'nt':
                import msvcrt
                msvcrt.locking(self.file.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(self.file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.file.close()
            raise RuntimeError('A spatial task supervisor already owns this runtime directory')

    def close(self):
        self.file.close()


def atomic_json(path, value):
    temporary = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        # Python readers on Windows briefly hold a handle that denies replace.
        # Retry that sharing violation while preserving the last complete JSON.
        for attempt in range(12):
            try:
                temporary.replace(path)
                return
            except PermissionError:
                if attempt == 11:
                    raise
                time.sleep(.02)
    finally:
        temporary.unlink(missing_ok=True)


def read_json(path):
    try:
        return json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}


def health(port):
    try:
        with urllib.request.urlopen('http://127.0.0.1:%d/health' % port, timeout=2) as response:
            value = json.load(response)
        if value.get('service') != 'g1-spatial-task':
            return {'status': 'unexpected_listener'}
        return value
    except (OSError, ValueError, urllib.error.URLError):
        return {'status': 'unreachable'}


def ssh_probe(args, command, stopped):
    process = subprocess.Popen(['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
                                args.host, command], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                               creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
    deadline = time.monotonic() + 12
    try:
        while not stopped():
            try:
                out, error = process.communicate(timeout=.2)
                if process.returncode:
                    raise ConnectionError('SSH probe failed: ' + error.decode(errors='replace').strip())
                return out
            except subprocess.TimeoutExpired:
                if time.monotonic() >= deadline:
                    raise ConnectionError('SSH probe timed out')
        raise InterruptedError('Stop requested')
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=3)


def check_board(args, stopped):
    serial = ssh_probe(args, 'cat /proc/device-tree/serial-number', stopped).decode('ascii').strip('\x00\r\n ')
    if serial != args.serial:
        raise ValueError('SSH board serial differs from the selected G1; refusing automatic reconnect')


def check_forward_ports(args, stopped):
    with socket.socket() as listener:
        if os.name == 'nt':
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        listener.bind(('127.0.0.1', args.bridge_port))
    # Probe only: never stop an existing listener or alter its configuration.
    # 9231 is reserved for the onboard renderer, including while it is stopped.
    candidates = list(range(9228, 9231)) if args.remote_task_port in range(9228, 9232) else [args.remote_task_port]
    script = ('import socket,json\n'
              'c=socket.create_connection(("127.0.0.1",%d),timeout=2);c.close()\n'
              'for port in %r:\n'
              ' s=socket.socket()\n'
              ' try:s.bind(("127.0.0.1",port))\n'
              ' except OSError:s.close();continue\n'
              ' s.close();print(json.dumps({"port":port}));break\n'
              'else:raise RuntimeError("all candidate task ports occupied; existing listeners preserved")\n'
              % (args.remote_bridge_port, candidates))
    result = json.loads(ssh_probe(args, 'python3 -c ' + shlex.quote(script), stopped))
    port = result.get('port')
    if type(port) is not int or port not in candidates:
        raise ValueError('invalid selected task port')
    args.remote_task_port = port


def verify_reverse_forward(args, stopped):
    script = ('import json,urllib.request\n'
              'd=json.load(urllib.request.urlopen("http://127.0.0.1:%d/health",timeout=2))\n'
              'assert d.get("service")=="g1-spatial-task" and d.get("instance_nonce")==%r\n'
              % (args.remote_task_port, args.instance_nonce))
    ssh_probe(args, 'python3 -c ' + shlex.quote(script), stopped)


def publish_endpoint(args, stopped):
    if args.remote_task_port not in range(9228, 9231):
        # Custom forwards are addressable via G1_SPATIAL_TASK_URL_OVERRIDE.
        return
    endpoint = dict(url='http://127.0.0.1:%d' % args.remote_task_port,
                    nonce=args.instance_nonce, serial=args.serial, run_id=args.instance_nonce,
                    updated_unix_s=time.time())
    # This runs on the Linux board even when the supervisor is on Windows.
    script = '''import fcntl, os, sys, tempfile
from pathlib import Path

root = Path.home() / ".cache/g1-spatial-tasks"
root.mkdir(mode=0o700, parents=True, exist_ok=True)

def publish(name):
    fd, path = tempfile.mkstemp(prefix="endpoint-", dir=root)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(sys.argv[1])
        os.replace(path, root / name)
    finally:
        Path(path).unlink(missing_ok=True)

with (root / "endpoint.lock").open("a") as lock, (root / "onboard.lock").open("a") as owner:
    fcntl.flock(lock, fcntl.LOCK_EX)
    publish("workstation-endpoint.json")
    try:
        fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        pass
    else:
        publish("endpoint.json")
'''
    command = shlex.join(['python3', '-c', script, json.dumps(endpoint, allow_nan=False)])
    ssh_probe(args, command, stopped)


def commands(args):
    tunnel = ['ssh', '-N', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8',
              '-o', 'ExitOnForwardFailure=yes', '-o', 'ServerAliveInterval=5',
              '-o', 'ServerAliveCountMax=3',
              '-L', '127.0.0.1:%d:127.0.0.1:%d' % (args.bridge_port, args.remote_bridge_port),
              '-R', '127.0.0.1:%d:127.0.0.1:%d' % (args.remote_task_port, args.port), args.host]
    service = [sys.executable, str(WORKSPACE / 'src/g1_spatial_memory/scripts/spatial_task_service.py'),
               '--bridge', 'http://127.0.0.1:%d' % args.bridge_port, '--port', str(args.port),
               '--state-dir', str(args.state_dir)]
    return tunnel, service


def supervisor(args):
    lock = OwnerLock(args.runtime_dir)
    processes = []
    stopping = False
    last_heartbeat_error = -1e30
    retry_at = 0
    failures = 0
    tunnel = None
    service = None
    run_id = uuid.uuid4().hex
    args.instance_nonce = run_id
    manifest = dict(run_id=run_id, supervisor_pid=os.getpid(), state='starting', supervisor_version=2,
                    host=args.host, serial=args.serial, port=args.port, bridge_port=args.bridge_port,
                    remote_bridge_port=args.remote_bridge_port,
                    requested_remote_task_port=args.remote_task_port,
                    remote_task_port=args.remote_task_port, state_dir=str(args.state_dir))

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    def stopped():
        return stopping or read_json(args.runtime_dir / 'stop.json').get('run_id') == run_id

    def launch(name, command):
        with (args.runtime_dir / (name + '.log')).open('ab', buffering=0) as log:
            process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                                       env=dict(os.environ, G1_SPATIAL_TASK_NONCE=run_id) if name == 'service' else None,
                                       creationflags=subprocess.CREATE_NO_WINDOW if os.name == 'nt' else 0)
        processes.append(process)
        manifest[name + '_pid'] = process.pid
        return process

    def end_tunnel():
        nonlocal tunnel
        if tunnel is not None:
            if tunnel.poll() is None:
                tunnel.terminate()
                tunnel.wait(timeout=3)
            processes.remove(tunnel)
            tunnel = None
        manifest['ssh_pid'] = None

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        manifest['heartbeat_unix_s'] = time.time()
        atomic_json(args.runtime_dir / 'run.json', manifest)
        if health(args.port)['status'] != 'unreachable':
            raise RuntimeError('Task service port already has a listener; no existing process was stopped')
        manifest.update(connection='retrying', connection_attempts=0)
        while not stopped():
            if service is not None and service.poll() is not None:
                raise RuntimeError('Owned task service exited; inspect service.log')
            if tunnel is not None and tunnel.poll() is not None:
                end_tunnel()
                manifest.update(connection='retrying', connection_error='SSH connection exited')
                retry_at = time.monotonic() + args.reconnect_initial_delay
            if tunnel is None and time.monotonic() >= retry_at:
                manifest['connection_attempts'] += 1
                try:
                    check_board(args, stopped)
                    check_forward_ports(args, stopped)
                    manifest['remote_task_port'] = args.remote_task_port
                    # Login while the robot is offline stays a small supervisor.
                    # Import/render/cache workers start once a verified bridge exists.
                    if service is None:
                        args.state_dir.mkdir(parents=True, exist_ok=True)
                        service = launch('service', commands(args)[1])
                    tunnel = launch('ssh', commands(args)[0])
                    verify_reverse_forward(args, stopped)
                    if tunnel.poll() is not None:
                        raise ConnectionError('SSH forwarding exited during verification')
                    publish_endpoint(args, stopped)
                    failures = 0
                    manifest.update(connection='connected', connection_error=None,
                                    verified_unix_s=time.time(), retry_after_unix_s=None)
                except (OSError, subprocess.SubprocessError) as error:
                    end_tunnel()
                    failures += 1
                    delay = min(args.reconnect_max_delay, args.reconnect_initial_delay * 2**min(failures-1, 10))
                    retry_at = time.monotonic() + delay
                    manifest.update(connection='retrying', connection_error=str(error),
                                    retry_after_unix_s=time.time()+delay)
            manifest.update(state='running', heartbeat_unix_s=time.time())
            try:
                atomic_json(args.runtime_dir / 'run.json', manifest)
            except OSError as error:
                # Reporting contention must not tear down a healthy task server.
                if time.monotonic() - last_heartbeat_error > 30:
                    print('Heartbeat write deferred: ' + str(error), file=sys.stderr, flush=True)
                    last_heartbeat_error = time.monotonic()
            time.sleep(.2)
    except Exception as error:
        manifest.update(state='failed', error=str(error))
        print(str(error), file=sys.stderr, flush=True)
    finally:
        for child in reversed(processes):
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=3)
        if manifest['state'] != 'failed':
            manifest['state'] = 'stopped'
        manifest['heartbeat_unix_s'] = time.time()
        try:
            atomic_json(args.runtime_dir / 'run.json', manifest)
        except OSError as error:
            print('Final state write deferred: ' + str(error), file=sys.stderr, flush=True)
        lock.close()
    return 1 if manifest['state'] == 'failed' else 0


def status(args):
    manifest = read_json(args.runtime_dir / 'run.json')
    # An OS lock, rather than a stored PID, identifies a live owner. A PID can
    # be reused after a reboot and must never authorize stopping a process.
    try:
        lock = OwnerLock(args.runtime_dir)
    except RuntimeError:
        manifest['owner_running'] = True
    else:
        lock.close()
        manifest['owner_running'] = False
    manifest['health'] = health(manifest.get('port', args.port))
    return manifest


def check_existing(args, current):
    """Reuse only this target/profile; a live PID alone does not identify a robot."""
    for key in ('host', 'port', 'bridge_port', 'remote_task_port', 'remote_bridge_port'):
        value = current.get('requested_remote_task_port', current.get(key)) if key == 'remote_task_port' else current.get(key)
        if value is not None and value != getattr(args, key):
            raise RuntimeError('Existing supervisor has a different ' + key + '; use its profile or stop it explicitly')
    if current.get('state_dir') and Path(current['state_dir']).resolve() != args.state_dir:
        raise RuntimeError('Existing supervisor uses a different persistent task directory')
    if current.get('serial') is None:
        # Version 1 manifests did not record the board. Authenticate it once
        # before reusing that owner; its current service and cache stay alive.
        check_board(args, lambda: False)
    elif current['serial'] != args.serial:
        raise RuntimeError('Existing supervisor belongs to a different board')


def read_autostart():
    if os.name != 'nt':
        raise RuntimeError('Login startup registration requires Windows')
    import winreg
    try:
        with winreg.OpenKey(winreg.HKEY_CURRENT_USER, AUTOSTART_KEY) as key:
            value, kind = winreg.QueryValueEx(key, AUTOSTART_NAME)
            if kind != winreg.REG_SZ:
                raise RuntimeError('Existing login startup entry has an unsupported registry type')
            return value
    except FileNotFoundError:
        return None


def write_autostart(command):
    import winreg
    with winreg.CreateKey(winreg.HKEY_CURRENT_USER, AUTOSTART_KEY) as key:
        if command is None:
            try:
                winreg.DeleteValue(key, AUTOSTART_NAME)
            except FileNotFoundError:
                pass
        else:
            winreg.SetValueEx(key, AUTOSTART_NAME, 0, winreg.REG_SZ, command)


def autostart_command(args):
    interpreter = Path(sys.executable).with_name('pythonw.exe')
    if not interpreter.is_file():
        raise RuntimeError('A sibling pythonw.exe is required for hidden Windows login startup')
    command = [str(interpreter), str(Path(__file__).resolve()), 'login']
    for name in ('host', 'serial', 'port', 'bridge_port', 'remote_bridge_port', 'remote_task_port',
                 'reconnect_initial_delay', 'reconnect_max_delay', 'runtime_dir', 'state_dir'):
        command.extend(['--' + name.replace('_', '-'), str(getattr(args, name))])
    return subprocess.list2cmdline(command)


def configure_autostart(args, enabled):
    old = read_autostart()
    script = str(Path(__file__).resolve())
    if old and script.casefold() not in old.casefold():
        raise RuntimeError('The login entry belongs to another workspace; it was preserved')
    if enabled:
        check_board(args, lambda: False)
    command = autostart_command(args) if enabled else None
    if old != command:
        # Registry changes are recoverable independently of process lifetime.
        backup = args.runtime_dir / 'autostart-backups' / (str(time.time_ns()) + '.json')
        backup.parent.mkdir(parents=True, exist_ok=True)
        atomic_json(backup, dict(name=AUTOSTART_NAME, key=AUTOSTART_KEY, previous=old, replacement=command))
        write_autostart(command)
    return dict(enabled=command is not None, command=command, changed=old != command)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['start', 'status', 'stop', 'run', 'login',
                                         'enable-autostart', 'disable-autostart', 'autostart-status'])
    parser.add_argument('--host', default='g1-15-wired', help='Explicit SSH connection alias')
    parser.add_argument('--serial', default='1421426022480', help='Expected physical board serial')
    parser.add_argument('--port', type=int, default=9228, help='Workstation loopback HTTP port')
    parser.add_argument('--bridge-port', type=int, default=18765, help='Workstation forwarded scene port')
    parser.add_argument('--remote-bridge-port', type=int, default=18765, help='Robot scene bridge port')
    parser.add_argument('--remote-task-port', type=int, default=9228, help='Robot reverse-forwarded task port')
    parser.add_argument('--reconnect-initial-delay', type=float, default=2,
                        help='Initial SSH retry delay in seconds')
    parser.add_argument('--reconnect-max-delay', type=float, default=60,
                        help='Maximum exponential SSH retry delay in seconds')
    parser.add_argument('--runtime-dir', type=Path, default=WORKSPACE / '.runtime/spatial_task',
                        help='Supervisor state and logs; stopping preserves this directory')
    parser.add_argument('--state-dir', type=Path, default=WORKSPACE / '.local_data/spatial_tasks',
                        help='Persistent task marks; independent of ROS point-pool lifetime')
    args = parser.parse_args(argv)
    if any(not 1 <= p <= 65535 for p in (args.port, args.bridge_port, args.remote_bridge_port, args.remote_task_port)):
        parser.error('Ports must be in 1..65535')
    if args.port == args.bridge_port or args.remote_bridge_port == args.remote_task_port:
        parser.error('Task and scene ports must differ on each host')
    if not .1 <= args.reconnect_initial_delay <= args.reconnect_max_delay <= 60:
        parser.error('Reconnect delays must satisfy 0.1 <= initial <= maximum <= 60 seconds')
    args.runtime_dir = args.runtime_dir.resolve()
    args.state_dir = args.state_dir.resolve()
    if args.action in ('enable-autostart', 'disable-autostart'):
        print(json.dumps(configure_autostart(args, args.action == 'enable-autostart'), ensure_ascii=False, indent=2))
        return 0
    if args.action == 'autostart-status':
        command = read_autostart()
        print(json.dumps(dict(enabled=command is not None, command=command), ensure_ascii=False, indent=2))
        return 0
    if args.action == 'run':
        return supervisor(args)
    if args.action == 'login':
        args.runtime_dir.mkdir(parents=True, exist_ok=True)
        with (args.runtime_dir / 'supervisor.log').open('a', encoding='utf-8') as log, \
                contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
            current = status(args)
            if current['owner_running']:
                check_existing(args, current)
                print('Login reused the existing workstation owner.', flush=True)
                return 0
            return supervisor(args)
    if args.action == 'status':
        print(json.dumps(status(args), ensure_ascii=False, indent=2))
        return 0
    current = status(args)
    if args.action == 'stop':
        if not current['owner_running']:
            print('No owned supervisor is running; no process was stopped.')
            return 0
        if not current.get('run_id'):
            raise RuntimeError('Supervisor is starting; retry stop after run.json is available')
        atomic_json(args.runtime_dir / 'stop.json', {'run_id': current['run_id']})
        for _ in range(40):
            time.sleep(.5)
            if not status(args)['owner_running']:
                print('Owned workstation service and SSH forwards stopped; task data preserved.')
                return 0
        raise RuntimeError('Stop is pending; inspect supervisor.log')
    if current['owner_running']:
        check_existing(args, current)
        print(json.dumps(current, ensure_ascii=False, indent=2))
        return 0
    # The detached supervisor takes the OS lock; competing starts fail there.
    arguments = list(sys.argv[1:] if argv is None else argv)
    arguments[0] = 'run'
    with (args.runtime_dir / 'supervisor.log').open('ab', buffering=0) as log:
        child = subprocess.Popen([sys.executable, str(Path(__file__).resolve()), *arguments],
                                 stdin=subprocess.DEVNULL, stdout=log, stderr=log,
                                 creationflags=(subprocess.CREATE_NEW_PROCESS_GROUP | subprocess.CREATE_NO_WINDOW)
                                 if os.name == 'nt' else 0, start_new_session=os.name != 'nt')
    for _ in range(40):
        time.sleep(.5)
        result = status(args)
        if result.get('supervisor_pid') != child.pid:
            continue
        if (result['owner_running'] and result.get('connection') == 'connected' and
                result['health'].get('service') == 'g1-spatial-task'):
            print(json.dumps(result, ensure_ascii=False, indent=2))
            return 0
        if result.get('state') == 'failed' and not result['owner_running']:
            raise RuntimeError(result.get('error', 'Supervisor startup failed'))
    if result['owner_running'] and result.get('supervisor_pid') == child.pid:
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    raise RuntimeError('Startup has not produced an owned supervisor; inspect logs and use status')


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (OSError, RuntimeError, subprocess.SubprocessError) as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(1)
