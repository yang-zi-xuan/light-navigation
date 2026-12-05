#!/usr/bin/env python3
"""Claim one D435 launcher slot per workspace and motor-output mode."""
import argparse
from dataclasses import dataclass
import fcntl
import json
import os
from pathlib import Path
import signal
import sys
import tempfile
import time


START_MARKER = "--astra-controller-owner"
NATIVE = "instinct_onboard/cpp/build/g1_four_policies"
CAMERA_CONTROL = "operations/g1_sensor_recorder/camera_control.py"
TAKEOVER_TIMEOUT = 48.0
# The camera manager allows up to 15 seconds to finish a cancelled acquisition.
CHILD_TIMEOUT = 18.0


@dataclass(frozen=True)
class Process:
    pid: int
    parent: int
    start: int
    argv: tuple


def _process(pid):
    path = Path("/proc") / str(pid)
    try:
        if path.stat().st_uid != os.getuid():
            return None
        fields = (path / "stat").read_text().rpartition(")")[2].split()
        argv = tuple(os.fsdecode(value) for value in (path / "cmdline").read_bytes().split(b"\0") if value)
        if fields[0] in {"Z", "X", "x"} or not argv:
            return None
        return Process(pid, int(fields[1]), int(fields[19]), argv)
    except (OSError, IndexError, ValueError):
        return None


def _command_path(process, argument):
    path = Path(argument)
    if not path.is_absolute():
        try:
            path = Path(os.readlink("/proc/{}/cwd".format(process.pid))) / path
        except OSError:
            return None
    return path.resolve()


def _launcher(process, root):
    return (process is not None and len(process.argv) > 1
            and Path(process.argv[0]).name in {"bash", "sh"}
            and _command_path(process, process.argv[1]) == root / "run_d435_cpp.sh")


def _controller(process, root):
    argv = process.argv
    binary = root / NATIVE
    offset = int(Path(argv[0]).name in {"bash", "sh"} and len(argv) > 1)
    if Path(argv[offset]).name != binary.name or _command_path(process, argv[offset]) != binary.resolve():
        return False
    try:
        option = len(argv) - 1 - argv[::-1].index("--root")
    except ValueError:
        # The native program defaults to its own cwd.
        return _command_path(process, ".") == root
    if option + 1 >= len(argv):
        return False
    return (_command_path(process, argv[option + 1]) == root
            or _launcher(_process(process.parent), root))


def _actuating(process):
    return "--nodryrun" in process.argv


def _alive(process):
    current = _process(process.pid)
    return current is not None and current.start == process.start


def _signal(process, number):
    if _alive(process):
        try:
            os.kill(process.pid, number)
        except ProcessLookupError:
            pass


def _wait(processes, deadline):
    pending = tuple(processes)
    while pending:
        pending = tuple(process for process in pending if _alive(process))
        if not pending or time.monotonic() >= deadline:
            break
        time.sleep(0.10)
    return pending


def _legacy(root, owner_pid, actuating):
    launchers, controllers, acquisitions = {}, {}, {}
    for path in Path("/proc").iterdir():
        if not path.name.isdigit():
            continue
        process = _process(int(path.name))
        if process is None or process.pid == owner_pid:
            continue
        if _controller(process, root) and _actuating(process) == actuating:
            controllers[process.pid] = process
        elif not (len(process.argv) > 2 and process.argv[2] == "acquire"
                  and Path(process.argv[1]).name == "camera_control.py"
                  and _command_path(process, process.argv[1]) == root.parent / CAMERA_CONTROL):
            continue
        parent = _process(process.parent)
        if (_launcher(parent, root) and parent.pid != owner_pid
                and _actuating(parent) == actuating and START_MARKER not in parent.argv):
            launchers[parent.pid] = parent
            if process.pid not in controllers:
                acquisitions[process.pid] = process
    return launchers, controllers, acquisitions


def _claim(root, owner_pid, lock_fd, record, actuating):
    owner = _process(owner_pid)
    if not _launcher(owner, root) or START_MARKER not in owner.argv or _actuating(owner) != actuating:
        raise RuntimeError("D435 launcher identity does not match this workspace")

    launchers, controllers, acquisitions = _legacy(root, owner_pid, actuating)
    try:
        previous = json.loads(record.read_text(encoding="utf-8"))
    except FileNotFoundError:
        previous = None
    if previous is not None:
        if (not isinstance(previous, dict) or type(previous.get("pid")) is not int
                or previous["pid"] <= 1 or type(previous.get("start")) is not int):
            raise RuntimeError("Invalid D435 controller owner record: " + str(record))
        process = _process(previous["pid"])
        if (process is not None and process.start == previous["start"]
                and process.pid != owner_pid):
            if not _launcher(process, root) or _actuating(process) != actuating:
                raise RuntimeError("D435 controller owner no longer matches this workspace")
            launchers[process.pid] = process

    deadline = time.monotonic() + TAKEOVER_TIMEOUT
    if launchers or controllers:
        print("Stopping the previous D435 controller in this workspace", flush=True)
    for process in launchers.values():
        _signal(process, signal.SIGTERM)
    for process in acquisitions.values():
        _signal(process, signal.SIGTERM)
    for process in controllers.values():
        if process.parent not in launchers:
            _signal(process, signal.SIGINT)

    children = {**controllers, **acquisitions}
    for process in _wait(children.values(), min(deadline, time.monotonic() + CHILD_TIMEOUT)):
        _signal(process, signal.SIGTERM)
    pending = _wait({**launchers, **children}.values(), deadline)
    if pending:
        raise RuntimeError("Previous D435 controller did not exit: "
                           + ", ".join(str(process.pid) for process in pending))

    # A parent may have launched its native process just before handling TERM.
    if _legacy(root, owner_pid, actuating)[1]:
        raise RuntimeError("Previous D435 controller is still running")
    try:
        fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as error:
        raise RuntimeError("D435 controller runtime lock is still held") from error
    with tempfile.NamedTemporaryFile(mode="w", dir=record.parent, prefix=".owner-", delete=False) as stream:
        temporary = Path(stream.name)
        try:
            json.dump({"pid": owner.pid, "start": owner.start}, stream)
            stream.close()
            temporary.replace(record)
        finally:
            temporary.unlink(missing_ok=True)


def _stop_child(owner_pid, child_pid):
    process = _process(child_pid)
    if process is None or process.parent != owner_pid or process.pid == os.getpid():
        return
    _signal(process, signal.SIGTERM)
    if _wait((process,), time.monotonic() + CHILD_TIMEOUT):
        raise RuntimeError("D435 controller child did not exit: " + str(process.pid))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subcommands = parser.add_subparsers(dest="operation", required=True)
    claim = subcommands.add_parser("claim")
    claim.add_argument("root", type=Path)
    claim.add_argument("owner_pid", type=int)
    claim.add_argument("lock_fd", type=int)
    claim.add_argument("record", type=Path)
    claim.add_argument("mode", choices=("dry-run", "actuated"))
    stop = subcommands.add_parser("stop-child")
    stop.add_argument("owner_pid", type=int)
    stop.add_argument("child_pid", type=int)
    args = parser.parse_args()
    try:
        if args.operation == "claim":
            _claim(args.root.resolve(), args.owner_pid, args.lock_fd, args.record, args.mode == "actuated")
        else:
            _stop_child(args.owner_pid, args.child_pid)
    except (RuntimeError, OSError, ValueError) as error:
        print("D435 controller: " + str(error), file=sys.stderr)
        return 73
    return 0


if __name__ == "__main__":
    sys.exit(main())
