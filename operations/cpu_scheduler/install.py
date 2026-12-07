#!/usr/bin/env python3
"""Install only CPU resource management. Never launch or restart robot software."""

import argparse
import json
import os
from pathlib import Path
import pwd
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import time


LIB = Path('/usr/local/lib/astra-cpu-scheduler')
CONFIG = Path('/etc/astra-cpu-scheduler.json')
UNITS = Path('/etc/systemd/system')
SERVICE = 'astra-cpu-scheduler.service'
PREPARE = 'astra-cpu-groups.service'


def render(account):
    """Keep boot-time root code/config outside the writable working tree."""
    if account.pw_uid == 0 or not re.fullmatch(r'[a-z_][a-z0-9_-]*[$]?', account.pw_name):
        raise ValueError('需要指定普通本机用户，例如 --user unitree')
    config = {'version': 1, 'uid': account.pw_uid, 'gid': account.pw_gid}
    prepare = '''[Unit]
Description=Astra CPU v1 resource groups
Before=astra-cpu-scheduler.service
After=local-fs.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/usr/bin/python3 /usr/local/lib/astra-cpu-scheduler/scheduler.py prepare
NoNewPrivileges=yes
ProtectHome=yes
PrivateTmp=yes
'''
    supervisor = '''[Unit]
Description=Astra dynamic CPU weight supervisor
Requires=astra-cpu-groups.service
After=astra-cpu-groups.service
StartLimitIntervalSec=60
StartLimitBurst=5

[Service]
Type=simple
User={uid}
Group={gid}
ExecStart=/usr/bin/python3 /usr/local/lib/astra-cpu-scheduler/scheduler.py daemon
Restart=on-failure
RestartSec=3
RuntimeDirectory=astra-cpu-scheduler
RuntimeDirectoryMode=0750
UMask=0027
NoNewPrivileges=yes
CapabilityBoundingSet=
ProtectSystem=full
ProtectHome=yes
PrivateTmp=yes
StandardOutput=journal
StandardError=journal
SyslogIdentifier=astra-cpu-scheduler

[Install]
WantedBy=multi-user.target
'''.format(uid=account.pw_uid, gid=account.pw_gid)
    return config, {PREPARE: prepare, SERVICE: supervisor}


def check_host(source):
    compile(source.read_bytes(), str(source), 'exec')
    if not Path('/sys/fs/cgroup/cpu/cpu.shares').is_file():
        raise RuntimeError('本安装器需要 cgroup v1 CPU 控制器；此机器未找到 cpu.shares')
    if not Path('/sys/fs/cgroup/cpu/cpuacct.usage').is_file():
        raise RuntimeError('CPU 与 cpuacct 必须挂载在同一层级')
    if not shutil.which('systemctl'):
        raise RuntimeError('未找到 systemctl')


def atomic_write(path, content, mode=0o644):
    if path.is_symlink():
        raise RuntimeError('拒绝替换符号链接: {}'.format(path))
    fd, temporary = tempfile.mkstemp(prefix='.' + path.name + '-', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
            os.fchmod(stream.fileno(), mode)
        os.replace(temporary, str(path))
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def wait_ready(timeout=5.0):
    """Type=simple being active alone does not prove the daemon initialized."""
    deadline = time.monotonic() + timeout
    while True:
        try:
            result = subprocess.run(
                ['/usr/bin/python3', str(LIB / 'scheduler.py'), 'status', '--json'],
                text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=2)
            status = json.loads(result.stdout)
        except (ValueError, subprocess.TimeoutExpired):
            status = {}
        if (isinstance(status, dict) and
                all(status.get(key) is True for key in
                    ('installed', 'enrollment_ready', 'daemon_fresh')) and
                result.returncode == 0):
            try:
                active = subprocess.run(['systemctl', 'is-active', '--quiet', SERVICE], timeout=2)
                if active.returncode == 0:
                    print(json.dumps(status, ensure_ascii=False, indent=2))
                    return
            except subprocess.TimeoutExpired:
                pass
        if time.monotonic() >= deadline:
            raise RuntimeError('调度后台未就绪；请检查 journalctl -u astra-cpu-scheduler.service -n 60')
        time.sleep(0.25)


def install_units(units):
    reload_needed = False
    for name, body in units.items():
        path = UNITS / name
        content = body.encode()
        try:
            info = path.lstat()
        except FileNotFoundError:
            pass
        else:
            if stat.S_ISLNK(info.st_mode):
                raise RuntimeError('拒绝替换符号链接: {}'.format(path))
            if (stat.S_ISREG(info.st_mode) and info.st_uid == 0
                    and stat.S_IMODE(info.st_mode) == 0o644 and path.read_bytes() == content):
                continue
        atomic_write(path, content)
        reload_needed = True

    subprocess.run(['systemctl', 'enable', '--no-reload', SERVICE], check=True)
    if not reload_needed:
        status = subprocess.run(['systemctl', 'show', '--property=NeedDaemonReload', '--value', *units],
                                check=True, stdout=subprocess.PIPE, text=True)
        reload_needed = 'yes' in status.stdout.split()
    if reload_needed:
        subprocess.run(['systemctl', 'daemon-reload'], check=True)


def existing_config(requested):
    """Preserve operator tuning on reinstall, never switch ownership implicitly."""
    try:
        info = CONFIG.lstat()
    except FileNotFoundError:
        return requested
    if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
        raise RuntimeError('已有系统配置权限不安全，请先由管理员检查')
    previous = json.loads(CONFIG.read_text())
    if (not isinstance(previous, dict) or type(previous.get('version')) is not int or
            previous.get('version') != 1):
        raise RuntimeError('已有配置版本无法升级')
    if any(previous.get(key) != requested[key] for key in ('uid', 'gid')):
        raise RuntimeError('已有调度服务属于其他用户；请勿直接覆盖其资源组配置')
    return previous


def install(source, config, units):
    if os.geteuid() != 0:
        raise RuntimeError('安装系统 CPU 资源组需要管理员权限，请使用文档中的 sudo 安装命令')
    config = existing_config(config)
    for path in (LIB, UNITS):
        if path.is_symlink():
            raise RuntimeError('拒绝使用符号链接目录: {}'.format(path))
        path.mkdir(parents=True, exist_ok=True)
        stat = path.stat()
        if stat.st_uid != 0 or stat.st_mode & 0o022:
            raise RuntimeError('系统安装目录必须由 root 所有且其他用户不可写: {}'.format(path))
    # An update stops only our supervisor. It never stops a robot workload.
    if subprocess.run(['systemctl', 'is-active', '--quiet', SERVICE]).returncode == 0:
        subprocess.run(['systemctl', 'stop', SERVICE], check=True)
    atomic_write(LIB / 'scheduler.py', source.read_bytes())
    atomic_write(CONFIG, (json.dumps(config, indent=2) + '\n').encode())
    install_units(units)
    subprocess.run(['systemctl', 'restart', PREPARE], check=True)
    subprocess.run(['systemctl', 'restart', SERVICE], check=True)
    wait_ready()
    print('调度服务已安装并设置开机启动。现有机器人进程未迁移、未重启；下次正常启动时自动归组。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--user', default=os.environ.get('SUDO_USER') or pwd.getpwuid(os.getuid()).pw_name)
    parser.add_argument('--check', action='store_true', help='只验证主机条件并显示配置，不安装')
    parser.add_argument('--output-dir', type=Path, help='仅导出配置和单元，供离线审查；不安装')
    args = parser.parse_args()
    source = Path(__file__).resolve().with_name('scheduler.py')
    try:
        account = pwd.getpwnam(args.user)
        config, units = render(account)
        check_host(source)
        if args.output_dir:
            if args.output_dir.resolve() in (UNITS.resolve(), LIB.resolve(), Path('/etc')):
                raise ValueError('--output-dir 只用于离线审查目录')
            args.output_dir.mkdir(parents=True, exist_ok=True)
            for name, body in units.items():
                atomic_write(args.output_dir / name, body.encode())
            atomic_write(args.output_dir / CONFIG.name, (json.dumps(config, indent=2) + '\n').encode())
            print('已导出审查文件: {}'.format(args.output_dir))
        elif args.check:
            print(json.dumps({'host_compatible': True, 'config': config,
                              'units': list(units), 'root_required_for_install': True}, indent=2))
        else:
            install(source, config, units)
    except (OSError, KeyError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        print('安装未完成: {}'.format(error), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
