#!/usr/bin/env python3
"""Report competing motion processes in the same ROS domain."""

import os
from pathlib import Path


EXECUTABLES = {
    "forward_path_tracking",
    "navigation_bridge_node",
    "navigation_bridge_sdk_node",
}


def is_motion_command(argv):
    if not argv:
        return False
    executable = Path(argv[0]).name
    if executable in EXECUTABLES:
        return True
    if (executable == "python" or executable.startswith("python3")) and len(argv) > 1:
        argv = argv[1:]
        executable = Path(argv[0]).name
    if executable != "ros2":
        return False
    launch = tuple(argv[1:4])
    if launch == ("launch", "g1_navigation_bringup", "fusion.launch.py"):
        return "actuate:=true" in argv[4:]
    return launch == ("launch", "navigation_bridge", "navigation_bridge.launch.py")


def conflicting_processes(proc, domain):
    for entry in sorted(Path(proc).iterdir()):
        if not entry.name.isdigit():
            continue
        try:
            status = (entry / "stat").read_text().rpartition(")")[2].split()[0]
            argv = [arg.decode(errors="replace") for arg in (entry / "cmdline").read_bytes().split(b"\0") if arg]
            if status in {"Z", "X"} or not is_motion_command(argv):
                continue
            try:
                environment = dict(
                    arg.split(b"=", 1) for arg in (entry / "environ").read_bytes().split(b"\0") if b"=" in arg
                )
            except PermissionError:
                yield entry.name, "unknown", Path(argv[0]).name
                continue
            source_domain = environment.get(b"ROS_DOMAIN_ID", b"0").decode()
            if source_domain == domain:
                yield entry.name, source_domain, Path(argv[0]).name
        except (OSError, IndexError, UnicodeDecodeError):
            continue


def main():
    domain = os.environ.get("ROS_DOMAIN_ID", "0")
    for pid, source_domain, executable in conflicting_processes("/proc", domain):
        print(f"PID={pid} domain={source_domain} executable={executable}")


if __name__ == "__main__":
    main()
