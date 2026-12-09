"""Transfer the old g1-15 collectors and passive navigation stack to LightNav."""
from dataclasses import dataclass
from contextlib import ExitStack, contextmanager
import errno
import os
from pathlib import Path
import shlex
import signal
import subprocess
import time

from configuration import select_profile


# These user units are a part of the other navigation checkout. The MID360
# driver supplies raw measurements to both projects and must keep running.
LEGACY_UNITS = {
    "robot-navigation-bridge.service": ("vln_demo/run_codex.sh", "--backend", "lidar", "--bridge-only"),
    **{"astra-spatial-" + component + ".service": ("spatial_memory/scripts/services.py", "run-" + component)
       for component in ("query", "memory", "body")},
}
ACTIVE = {"active", "activating", "reloading", "deactivating"}
OTHER_CAPTURE_UNITS = ("astra-phone-sensors.service", "astra-lightnav-old-g1-phone.service",
                       "astra-lightnav-old-g1-bridge.service")
ROS_CLI = "/opt/ros/foxy/bin/ros2"


@contextmanager
def takeover_lock():
    """Hold the old launchers' own locks until the new units finish starting."""
    import fcntl
    import stat
    lock_dir = Path.home() / ".cache/g1-debug-locks"
    lock_dir.mkdir(parents=True, exist_ok=True)
    with ExitStack() as stack:
        # Legacy fusion only holds takeover.lock while registering a generation.
        # Standalone SONIC holds sonic-motion.lock exclusively through its exit;
        # a passive combined launcher may already hold a compatible shared lock.
        for name, mode, message in (
                ("takeover.lock", fcntl.LOCK_EX, "其他导航工作区正在接管，请稍后重试"),
                ("sonic-motion.lock", fcntl.LOCK_SH, "旧运控已占用运动出口。请让机器人停稳，在旧运控终端正常退出后重试")):
            fd = os.open(lock_dir / name, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
            stack.callback(os.close, fd)
            st = os.fstat(fd)
            if not stat.S_ISREG(st.st_mode) or st.st_uid != os.getuid():
                raise ValueError("接管锁归属异常 " + name)
            try:
                fcntl.flock(fd, mode | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError(message) from exc
        yield


@dataclass(frozen=True)
class Process:
    pid: int
    start: int
    ppid: int
    argv: tuple
    cwd: str
    user_unit: str


def process(pid):
    path = Path("/proc") / str(pid)
    try:
        if path.stat().st_uid != os.getuid():
            return None
        stat = (path / "stat").read_text().rpartition(")")[2].split()
        if stat[0] in {"Z", "X"}:
            return None
        args = tuple(os.fsdecode(x) for x in (path / "cmdline").read_bytes().rstrip(b"\0").split(b"\0"))
        groups = (path / "cgroup").read_text().splitlines()
        service = next((part for line in groups for part in reversed(line.split("/"))
                        if part.endswith(".service") and not part.startswith("user@")), "")
        return Process(pid, int(stat[19]), int(stat[1]), args, os.readlink(path / "cwd"), service)
    except (FileNotFoundError, ProcessLookupError, PermissionError, IndexError):
        return None


def role(p, legacy):
    if not p.argv:
        return ""
    entry, *args = p.argv
    if Path(entry).name in {"python", "python3", "python3.8", "bash", "sh"} and args:
        entry, *args = args
    def path(value):
        return (Path(p.cwd) / value).resolve().as_posix()

    root = legacy.as_posix()
    nav = root + "/lidar_navigation"
    sensors = legacy / "zixuan.yang-dev"
    if entry == ROS_CLI and args[:3] == ["launch", "sensor_hub", "sensor_hub.launch.py"]:
        config = next((arg[8:] for arg in args if arg.startswith("config:=")), "")
        if config and Path(p.cwd).resolve() == sensors and legacy in (sensors / config).resolve().parents:
            return "camera"
    if not ("/" in entry or Path(entry).name in {"sonic_planner", "g1_four_policies", "navigation_bridge_sdk_node"}):
        return ""
    entry = path(entry)
    # A colcon --symlink-install launch may present its executable from
    # install/, build/ or the Python package's source scripts under src/.
    nav_package = (entry.startswith(nav + "/install/") and "/lib/" in entry
                   or entry.startswith(nav + "/build/") or entry.startswith(nav + "/src/"))
    sensor_package = (entry.startswith(sensors.as_posix() + "/install/sensor_hub/")
                      or entry.startswith(sensors.as_posix() + "/build/sensor_hub/")
                      or entry.startswith(sensors.as_posix() + "/sensor_hub/"))
    if entry == nav + "/scripts/run_sonic_motion.py" or (
            entry == root + "/sonic_g1/build/sonic_planner" and any(v in args for v in ("--run", "--release-motion"))):
        return "motor"
    if (entry.startswith(root + "/hiking_deploy_g1/") and Path(entry).name == "g1_four_policies"
            and "--dryrun" not in args):
        return "motor"
    if (nav_package and "/navigation_bridge/" in entry and
            (Path(entry).name == "navigation_bridge_sdk_node" or
             (Path(entry).name == "navigation_bridge_node" and any(v in args for v in ("--actuate", "actuate:=true"))))):
        return "motor"
    if entry == nav + "/scripts/g1_process_lifecycle.py" and "--run-owned" in args:
        at = args.index("--run-owned")
        if (len(args) < at+7 or path(args[at+1]) != nav or
                args[at+2:at+7] != ["--", "ros2", "launch", "g1_navigation_bringup", "fusion.launch.py"]):
            return "unknown-owner"
        settings = args[at+7:]
        if (settings.count("actuate:=false") != 1 or any(v.startswith(("actuate:=", "sonic_takeover:="))
                and v not in {"actuate:=false", "sonic_takeover:=false"} for v in settings)
                or any(v.startswith("--companion") for v in args)):
            return "motor"
        return "fusion"
    # Detect a surviving old worker even if its launcher has already exited.
    nav_nodes = {"navigation_diagnostics_node", "body_odometry_node", "point_lio_enhance_node", "relative_goal_bridge",
                 "waypoint_queue", "global_planning", "forward_path_tracking", "navigation_manager", "navigation_bridge_node"}
    sensor_nodes = {"phone_camera_node", "phone_gps_node", "phone_navigation_node", "pocket3_node", "pocket4_node",
                    "odometry_node", "g1_node", "realsense_node", "buffer_manager", "lifecycle_node", "supervisor_node"}
    if ((nav_package and Path(entry).stem in nav_nodes) or
            (sensor_package and Path(entry).stem in sensor_nodes)):
        return "worker"
    return ""


def unit_state(name):
    cmd = ["systemctl", "--user", "show", name, "--property=Id,LoadState,ActiveState,ExecStart"]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=5, env=dict(os.environ, LC_ALL="C"))
    fields = dict(line.split("=", 1) for line in r.stdout.splitlines() if "=" in line)
    if fields.get("LoadState") == "not-found":
        return fields
    if r.returncode or fields.get("Id") != name or not fields.get("ActiveState"):
        raise ValueError("无法核实用户服务 " + name)
    return fields


def owns_unit(state, legacy, signature):
    # systemctl show returns the configured command even if its shell has
    # exec'd a Python module, or Restart=always is between generations.
    command = state.get("ExecStart", "").partition("argv[]=")[2].partition(" ;")[0]
    try:
        args = shlex.split(command)
    except ValueError:
        return False
    return (len(args) >= 2 and args[0] in {"/bin/bash", "/usr/bin/bash", "/usr/bin/python3"}
            and Path(args[1]).is_absolute() and Path(args[1]).resolve() == legacy / signature[0]
            and args[2:] == list(signature[1:]))


def legacy_checkouts(main, active):
    """Use the old repository's own registrations, never a scan of the home directory."""
    if not (main / ".git").is_dir():
        return ()
    env = {k: v for k, v in os.environ.items() if k not in {"GIT_DIR", "GIT_WORK_TREE", "GIT_COMMON_DIR"}}
    listing = subprocess.run(["git", "-C", str(main), "worktree", "list", "--porcelain"],
                             check=True, capture_output=True, text=True, env=env, timeout=5).stdout
    common = (main / ".git").resolve()
    roots = set()
    for line in listing.splitlines():
        if not line.startswith("worktree "):
            continue
        path = Path(line[len("worktree "):])
        if not path.is_absolute() or path.resolve() != path or path == active or not path.is_dir():
            continue
        if path.stat().st_uid != os.getuid() or not (path / ".git").exists():
            continue
        lifecycle = path / "lidar_navigation/scripts/g1_process_lifecycle.py"
        sensors = path / "zixuan.yang-dev/sensor_hub"
        if not lifecycle.is_file() or not sensors.is_dir() or path not in lifecycle.resolve().parents or path not in sensors.resolve().parents:
            continue
        # A prunable registration may now point at an unrelated clone or at
        # a subdirectory of the main checkout. Verify both Git identities.
        found = subprocess.run(["git", "-C", str(path), "rev-parse", "--show-toplevel", "--git-common-dir"],
                               capture_output=True, text=True, env=env, timeout=5)
        lines = found.stdout.splitlines()
        if (found.returncode == 0 and len(lines) == 2 and Path(lines[0]).resolve() == path
                and (path / lines[1]).resolve() == common):
            roots.add(path)
    return tuple(sorted(roots, key=lambda p: (-len(p.parts), str(p))))


def discover(roots):
    units, owners, blockers = [], [], []
    for name in OTHER_CAPTURE_UNITS:
        if unit_state(name).get("ActiveState") in ACTIVE:
            blockers.append("其他采集或桥接服务仍在使用，请从原入口停止 " + name)
    for name, signature in LEGACY_UNITS.items():
        state = unit_state(name)
        if state.get("ActiveState") in ACTIVE:
            owner = next((root for root in roots if owns_unit(state, root, signature)), None)
            if owner:
                units.append((name, owner))
            else:
                blockers.append("同名服务归属不同，请核实 " + name)
    table = {p.pid: p for d in Path("/proc").iterdir() if d.name.isdecimal()
             for p in [process(int(d.name))] if p is not None}
    roles = {}
    for p in table.values():
        for root in roots:
            value = role(p, root)
            if value:
                roles[p.pid] = (value, root)
                break
    unit_roots = dict(units)
    for pid, (value, root) in roles.items():
        p = table[pid]
        if value == "motor":
            blockers.append(f"旧运控 PID {pid}。请让机器人停稳，在原运控终端正常退出后重试")
        elif value in {"fusion", "camera"} and not p.user_unit:
            owners.append((value, p, root))
        elif value == "unknown-owner" or (value in {"fusion", "camera"} and unit_roots.get(p.user_unit) != root):
            blockers.append(f"启动器归属或参数不明确，检查 PID {pid}")
        elif value == "worker":
            parent = p
            # A passive launch controls its children. An independent bridge
            # under the motor owner is covered by the motor blocker above.
            while parent.ppid in table and parent.ppid != parent.pid:
                parent = table[parent.ppid]
                parent_role, parent_root = roles.get(parent.pid, ("", None))
                if parent_root == root and parent_role in {"fusion", "camera", "motor", "unknown-owner"}:
                    break
            else:
                if unit_roots.get(p.user_unit) != root and p.user_unit != "astra-mid360s.service":
                    blockers.append(f"旧节点缺少已识别的启动器，检查 PID {pid}")
    return units, owners, blockers


def interrupt_owner(p, expected, legacy):
    # Jetson Foxy's Python 3.8 predates os.pidfd_open; its Linux 5.10
    # kernel supports both pidfd syscalls on aarch64.
    import ctypes
    libc = ctypes.CDLL(None, use_errno=True)
    libc.syscall.restype = ctypes.c_long
    if hasattr(os, "pidfd_open"):
        try:
            fd = os.pidfd_open(p.pid)
        except ProcessLookupError:
            return
    else:
        if os.uname().machine != "aarch64":
            raise ValueError("本机缺少 pidfd 接口")
        fd = libc.syscall(ctypes.c_long(434), ctypes.c_int(p.pid), ctypes.c_uint(0))
        if fd < 0:
            err = ctypes.get_errno()
            if err == errno.ESRCH:
                return
            raise OSError(err, os.strerror(err))
    try:
        current = process(p.pid)
        if current is None or current.start != p.start:
            return
        if current.user_unit or role(current, legacy) != expected or current.argv != p.argv:
            raise ValueError(f"PID {p.pid} 的归属已改变，请重新预览")
        if hasattr(signal, "pidfd_send_signal"):
            signal.pidfd_send_signal(fd, signal.SIGINT)
        elif libc.syscall(ctypes.c_long(424), ctypes.c_int(fd), ctypes.c_int(signal.SIGINT),
                          ctypes.c_void_p(None), ctypes.c_uint(0)) < 0:
            err = ctypes.get_errno()
            raise OSError(err, os.strerror(err))
    except ProcessLookupError:
        pass
    finally:
        os.close(fd)


def prepare_takeover(root, profile, dry_run=False):
    if profile not in ("g1-11", "g1-15") or select_profile(profile) != profile:
        raise ValueError("跨工作区接管仅用于已配置的 G1 #11 或 #15")
    legacy = (Path.home() / "astra-navigation").resolve()
    active = Path(root).resolve()
    if active == legacy:
        raise ValueError("请从独立的 LightNav 工作区执行接管")
    def snapshot():
        return discover(legacy_checkouts(legacy, active))
    units, owners, blockers = snapshot()
    for name, checkout in units:
        print("将停止用户服务", name, checkout)
    for kind, p, checkout in owners:
        print("将正常退出", "相机采集" if kind == "camera" else "融合导航", "PID", p.pid, checkout)
    for message in blockers:
        print("需先处理", message)
    if not (units or owners or blockers):
        print("旧工作区无导航或采集冲突")
    if dry_run:
        return not blockers
    if blockers:
        raise ValueError("接管尚未开始，请处理上述冲突后重试")
    if units or owners:
        current_units, current_owners, blocked = snapshot()
        if blocked or current_units != units or current_owners != owners:
            raise ValueError("运行状态在接管前已改变，请重新预览")
    if units:
        subprocess.run(["systemctl", "--user", "stop", *(name for name, _ in units)], check=True, timeout=100)
    for kind, p, checkout in owners:
        interrupt_owner(p, kind, checkout)
    deadline = time.monotonic() + 16
    while True:
        units, owners, blockers = snapshot()
        if not (units or owners or blockers):
            return True
        if time.monotonic() >= deadline:
            pending = [name for name, _ in units] + [f"{kind} PID {p.pid}" for kind, p, _ in owners] + blockers
            raise ValueError("旧工作区仍占用资源，请检查 " + "；".join(pending))
        time.sleep(.3)
