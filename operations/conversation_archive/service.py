#!/usr/bin/env python3
"""Manage the unprivileged conversation recorder, without changing either client."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import time

ARCHIVE_DIR = Path(__file__).resolve().parent
WORKSPACE = ARCHIVE_DIR.parents[1]
NAME = 'astra-conversation-archive.service'


def unit_text():
    arguments = ['/bin/bash', str(ARCHIVE_DIR / 'run_archive.sh'),
                 '--claude-home', os.environ.get('CLAUDE_CONFIG_DIR', str(Path.home() / '.claude')),
                 '--codex-home', os.environ.get('CODEX_HOME', str(Path.home() / '.codex')), 'watch']
    command = ' '.join(shlex.quote(arg.replace('%', '%%').replace('$', '$$')) for arg in arguments)
    return '''[Unit]
Description=Local Codex and Claude Code conversation archive

[Service]
Type=simple
ExecStart={command}
Restart=on-failure
RestartSec=3
Nice=10
IOSchedulingClass=idle
UMask=0077
NoNewPrivileges=yes
TimeoutStopSec=10

[Install]
WantedBy=default.target
'''.format(command=command)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('install', 'status', 'stop', 'start', 'disable', 'print-unit'))
    args = parser.parse_args()
    if args.action == 'print-unit':
        print(unit_text(), end='')
        return
    if args.action == 'install':
        directory = Path.home() / '.config/systemd/user'
        directory.mkdir(parents=True, exist_ok=True)
        path = directory / NAME
        if path.is_symlink():
            raise RuntimeError('refusing symlink service file')
        path.write_text(unit_text())
        subprocess.run(['systemctl', '--user', 'daemon-reload'], check=True)
        subprocess.run(['systemctl', '--user', 'enable', NAME], check=True)
        subprocess.run(['systemctl', '--user', 'restart', NAME], check=True)
        subprocess.run(['systemctl', '--user', 'is-active', NAME], check=True)
        from archive import status
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            report = status(WORKSPACE / '.runtime/conversation_logs')
            pid = subprocess.check_output(['systemctl', '--user', 'show', NAME, '-p', 'MainPID', '--value'],
                                          text=True, timeout=3).strip()
            if report.get('fresh') and str(report.get('pid')) == pid:
                print('后台归档已就绪，模型调用数为 0。目录：' + str(WORKSPACE / '.runtime/conversation_logs'))
                return
            time.sleep(0.25)
        raise RuntimeError('服务尚未提供新鲜归档状态，请查看 journalctl --user -u ' + NAME)
    elif args.action == 'disable':
        subprocess.run(['systemctl', '--user', 'disable', '--now', NAME], check=True)
    else:
        subprocess.run(['systemctl', '--user', args.action, NAME], check=True)


if __name__ == '__main__':
    main()
