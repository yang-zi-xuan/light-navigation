#!/usr/bin/env python3
"""CPU v1 weighted scheduling with a nice fallback for uninstalled hosts."""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import stat
import sys
import time


DEFAULT_CONFIG = Path("/etc/astra-cpu-scheduler.json")
NORMAL = {"control": 8192, "localization": 4096, "critical-sensors": 4096,
          "realtime-audio": 4096, "navigation": 2048, "phone": 2048,
          "realtime-video": 1024, "background": 512}
PRESSURE = dict(NORMAL, background=128)
PROFILES = {"normal": NORMAL, "pressure": PRESSURE}
FALLBACK_NICE = dict.fromkeys(NORMAL, 0)
FALLBACK_NICE.update({"realtime-video": 4, "background": 8})
DEFAULTS = {
    "cgroup_mount": "/sys/fs/cgroup/cpu",
    "state_dir": "/run/astra-cpu-scheduler",
    "interval_seconds": 1.0,
    "enter_samples": 3,
    "exit_samples": 10,
    "min_dwell_seconds": 10.0,
    "pressure_cpu_fraction": 0.85,
    "recovery_cpu_fraction": 0.65,
    "pressure_wait_fraction": 0.20,
    "recovery_wait_fraction": 0.05,
}


class SchedulerError(RuntimeError):
    pass


def parse_config(data):
    if not isinstance(data, dict):
        raise SchedulerError("配置必须是 JSON 对象")
    unknown = set(data) - set(DEFAULTS) - {"version", "uid", "gid"}
    if unknown:
        raise SchedulerError("未知配置字段: " + ", ".join(sorted(unknown)))
    if data.get("version") != 1 or isinstance(data.get("version"), bool):
        raise SchedulerError("仅支持配置 version=1")
    config = dict(DEFAULTS, **data)
    for name in ("uid", "gid", "enter_samples", "exit_samples"):
        value = config.get(name)
        if type(value) is not int or value < 1:
            raise SchedulerError(name + " 必须是正整数")
    for name in ("interval_seconds", "min_dwell_seconds",
                 "pressure_cpu_fraction", "recovery_cpu_fraction",
                 "pressure_wait_fraction", "recovery_wait_fraction"):
        value = config[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise SchedulerError(name + " 必须是有限数值")
    if not 0.2 <= config["interval_seconds"] <= 60:
        raise SchedulerError("interval_seconds 必须在 0.2 到 60 之间")
    if config["min_dwell_seconds"] < 0:
        raise SchedulerError("min_dwell_seconds 不能为负")
    for metric in ("cpu", "wait"):
        if not 0 <= config["recovery_" + metric + "_fraction"] < config["pressure_" + metric + "_fraction"] <= 1:
            raise SchedulerError(metric + " 恢复阈值必须低于压力阈值，范围为 0 到 1")
    for name in ("cgroup_mount", "state_dir"):
        value = config[name]
        if not isinstance(value, str) or not Path(value).is_absolute() or ".." in Path(value).parts:
            raise SchedulerError(name + " 必须是规范绝对路径")
    return config


def load_config(path=DEFAULT_CONFIG):
    path = Path(path)
    try:
        info = path.lstat()
    except FileNotFoundError:
        return None
    if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o022:
        raise SchedulerError("调度配置必须是 root 所有且不可被组/其他用户写入的普通文件: " + str(path))
    # O_NOFOLLOW also rejects replacement by a symlink between lstat and open.
    fd = os.open(str(path), os.O_RDONLY | os.O_NOFOLLOW)
    with os.fdopen(fd, "r") as stream:
        opened = os.fstat(stream.fileno())
        if opened.st_uid != 0 or opened.st_mode & 0o022 or not stat.S_ISREG(opened.st_mode):
            raise SchedulerError("调度配置权限不安全")
        return parse_config(json.load(stream))


def read_int(path):
    return int(Path(path).read_text().strip())


def write_int(path, value):
    Path(path).write_text(str(value) + "\n")


def cpu_membership(pid, proc_root=Path("/proc")):
    for line in (Path(proc_root) / str(pid) / "cgroup").read_text().splitlines():
        _, controllers, location = line.split(":", 2)
        if "cpu" in controllers.split(","):
            return location
    raise SchedulerError("进程没有 CPU v1 控制器: " + str(pid))


def process_start(pid, proc_root=Path("/proc")):
    value = (Path(proc_root) / str(pid) / "stat").read_text()
    return value[value.rfind(")") + 2:].split()[19]


def boot_id(proc_root=Path("/proc")):
    return (Path(proc_root) / "sys/kernel/random/boot_id").read_text().strip()


def verify_enrollment_target(role, pid, parent, uid, proc_root):
    if role not in NORMAL:
        raise SchedulerError("未知角色: " + role)
    expected_pid = os.getppid() if parent else os.getpid()
    if pid != expected_pid:
        raise SchedulerError("只允许加入当前进程或直接父进程")
    if os.getuid() != uid or (Path(proc_root) / str(pid)).stat().st_uid != uid:
        raise SchedulerError("进程用户与调度配置不符")


def apply_nice_fallback(role, pid, parent=False, proc_root=Path("/proc")):
    verify_enrollment_target(role, pid, parent, os.getuid(), proc_root)
    current = os.getpriority(os.PRIO_PROCESS, pid)
    minimum = FALLBACK_NICE[role]
    if minimum and current < minimum:
        os.setpriority(os.PRIO_PROCESS, pid, minimum)
        current = os.getpriority(os.PRIO_PROCESS, pid)
        if current < minimum:
            raise SchedulerError("nice 调整后回读不一致: " + str(pid))
    return current


class Groups:
    def __init__(self, config, proc_root=Path("/proc")):
        self.config = config
        self.mount = Path(config["cgroup_mount"])
        self.name = "astra-" + str(config["uid"])
        self.root = self.mount / self.name
        self.proc = Path(proc_root)

    def verify_mount(self):
        actual = os.path.realpath(str(self.mount))
        for line in (self.proc / "mounts").read_text().splitlines():
            parts = line.split()
            if len(parts) >= 4 and parts[2] == "cgroup" and os.path.realpath(parts[1]) == actual:
                controllers = set(parts[3].split(","))
                if {"cpu", "cpuacct"} <= controllers:
                    if (self.mount / "cpu.shares").is_file() and (self.mount / "cpuacct.usage").is_file():
                        return
        raise SchedulerError("需要已挂载的 cgroup v1 cpu,cpuacct 控制器: " + str(self.mount))

    def prepare(self):
        if os.geteuid() != 0:
            raise SchedulerError("prepare 需要管理员权限")
        self.verify_mount()
        self.root.mkdir(exist_ok=True)
        os.chown(str(self.root), 0, 0)
        write_int(self.root / "cpu.shares", 1024)
        write_int(self.root / "cpu.cfs_quota_us", -1)
        for role, shares in NORMAL.items():
            group = self.root / role
            group.mkdir(exist_ok=True)
            os.chown(str(group), 0, 0)
            write_int(group / "cpu.shares", shares)
            write_int(group / "cpu.cfs_quota_us", -1)
            for filename in ("cpu.shares", "cgroup.procs"):
                os.chown(str(group / filename), self.config["uid"], self.config["gid"])
            if role == "background" and (group / "tasks").is_file():
                os.chown(str(group / "tasks"), self.config["uid"], self.config["gid"])
        self.validate(require_write=False)

    def validate(self, require_write=True):
        self.verify_mount()
        if read_int(self.root / "cpu.shares") != 1024 or read_int(self.root / "cpu.cfs_quota_us") != -1:
            raise SchedulerError("父资源组 shares/CPU 配额与配置不符")
        for role in NORMAL:
            group = self.root / role
            if read_int(group / "cpu.shares") not in {NORMAL[role], PRESSURE[role]}:
                raise SchedulerError(role + " cpu.shares 与策略不符")
            if read_int(group / "cpu.cfs_quota_us") != -1:
                raise SchedulerError(role + " 存在 CPU 配额限制")
            if require_write:
                for filename in ("cpu.shares", "cgroup.procs"):
                    if not os.access(str(group / filename), os.W_OK):
                        raise SchedulerError("资源组不可写: " + str(group / filename))

    def join(self, role, pid, parent=False):
        verify_enrollment_target(role, pid, parent, self.config["uid"], self.proc)
        self.validate()
        location = "/" + self.name + "/" + role
        if cpu_membership(pid, self.proc) != location:
            write_int(self.root / role / "cgroup.procs", pid)
        if cpu_membership(pid, self.proc) != location:
            raise SchedulerError("CPU 资源组加入后回读不一致: " + str(pid))

    def set_profile(self, profile):
        if profile not in PROFILES:
            raise SchedulerError("未知调度策略")
        for role, shares in PROFILES[profile].items():
            path = self.root / role / "cpu.shares"
            if read_int(path) != shares:
                write_int(path, shares)
            if read_int(path) != shares:
                raise SchedulerError("cpu.shares 回读失败: " + role)

    def pids(self, role):
        return sorted({int(pid) for pid in (self.root / role / "cgroup.procs").read_text().split()})

    def details(self):
        result = {}
        for role in NORMAL:
            group = self.root / role
            members = []
            for pid in self.pids(role):
                try:
                    directory = self.proc / str(pid)
                    status = dict(line.split(":", 1) for line in (directory / "status").read_text().splitlines() if ":" in line)
                    members.append({"pid": pid, "comm": (directory / "comm").read_text().strip(),
                                    "cpu_cgroup": cpu_membership(pid, self.proc),
                                    "cpus_allowed_list": status.get("Cpus_allowed_list", "").strip()})
                except (OSError, ValueError, SchedulerError):
                    continue  # Processes can exit while a status snapshot is collected.
            result[role] = {"shares": read_int(group / "cpu.shares"),
                            "quota_us": read_int(group / "cpu.cfs_quota_us"),
                            "period_us": read_int(group / "cpu.cfs_period_us"),
                            "cpu_usage_ns": read_int(group / "cpuacct.usage"),
                            "members": members}
        return result


class Policy:
    def __init__(self, config, now):
        self.config = config
        self.profile = "normal"
        self.changed = now
        self.high = 0
        self.low = 0

    def update(self, metrics, now):
        cfg = self.config
        if not metrics["control_active"]:
            self.high = self.low = 0
            requested = "normal"
        else:
            cpu = metrics.get("cpu_fraction")
            wait = metrics.get("control_wait_fraction")
            # Ignore ratios dominated by a few microseconds on rarely runnable threads.
            enough_wait = metrics.get("control_wait_delta_ns", 0) >= max(
                1.0, metrics.get("sample_seconds") or cfg["interval_seconds"]) * 10_000_000
            high = ((cpu is not None and cpu >= cfg["pressure_cpu_fraction"]) or
                    (wait is not None and enough_wait and wait >= cfg["pressure_wait_fraction"]))
            # Missing measurements must not be mistaken for healthy measurements.
            low = (cpu is not None and wait is not None and
                   cpu <= cfg["recovery_cpu_fraction"] and
                   (not enough_wait or wait <= cfg["recovery_wait_fraction"]))
            self.high = self.high + 1 if high else 0
            self.low = self.low + 1 if low else 0
            requested = self.profile
            if now - self.changed >= cfg["min_dwell_seconds"]:
                if self.profile == "normal" and self.high >= cfg["enter_samples"]:
                    requested = "pressure"
                elif self.profile == "pressure" and self.low >= cfg["exit_samples"]:
                    requested = "normal"
        if requested == self.profile:
            return False
        self.profile = requested
        self.changed = now
        self.high = self.low = 0
        return True


def read_cpu_ticks(proc_root=Path("/proc")):
    rows = {}
    with (proc_root / "stat").open() as stream:
        for line in stream:
            fields = line.split(maxsplit=9)
            name = fields[0] if fields else ""
            if name != "cpu" and not (name.startswith("cpu") and name[3:].isdigit()):
                break
            try:
                ticks = tuple(int(value) for value in fields[1:9])
            except ValueError:
                continue
            # Guest time (columns 9 and 10) is already included in user/nice.
            if len(ticks) == 8 and min(ticks) >= 0:
                rows[name] = ticks
    if "cpu" not in rows:
        raise SchedulerError("无法读取系统 CPU 计数")
    return rows


def busy_fraction(previous, current):
    if previous is None:
        return None
    delta = [after - before for before, after in zip(previous, current)]
    total = sum(delta)
    if min(delta) < 0 or total == 0:
        return None  # Counter reset or no elapsed ticks; the next sample can recover.
    return (total - delta[3] - delta[4]) / total


def cpu_usage(previous, current):
    return {"cpu_fraction": busy_fraction(previous.get("cpu"), current["cpu"]),
            "per_core_cpu_fraction": {name: busy_fraction(previous.get(name), ticks)
                                      for name, ticks in current.items() if name != "cpu"}}


def sample_cpu_usage(seconds, proc_root=Path("/proc")):
    previous = read_cpu_ticks(proc_root)
    started = time.monotonic()
    time.sleep(seconds)
    current = read_cpu_ticks(proc_root)
    return {"sample_seconds": time.monotonic() - started, **cpu_usage(previous, current)}


class Sampler:
    def __init__(self, groups):
        self.groups = groups
        self.previous_cpu = {}
        self.previous_tasks = {}
        self.previous_time = None

    def sample(self):
        now = time.monotonic()
        elapsed = None if self.previous_time is None else now - self.previous_time
        self.previous_time = now
        cpu = read_cpu_ticks(self.groups.proc)
        usage = cpu_usage(self.previous_cpu, cpu)
        self.previous_cpu = cpu
        tasks = {}
        runtime = wait = observed = 0
        pids = self.groups.pids("control")
        for pid in pids:
            try:
                pid_start = process_start(pid, self.groups.proc)
                directories = list((self.groups.proc / str(pid) / "task").iterdir())
            except (OSError, ValueError, IndexError):
                continue
            for directory in directories:
                try:
                    values = [int(value) for value in (directory / "schedstat").read_text().split()[:2]]
                    # Thread start time prevents a reused TID from corrupting a delta.
                    tid_start = process_start(directory.name, self.groups.proc / str(pid) / "task")
                    key = (pid, pid_start, directory.name, tid_start)
                    tasks[key] = values
                    previous = self.previous_tasks.get(key)
                    if previous is not None:
                        dr, dw = values[0] - previous[0], values[1] - previous[1]
                        if dr >= 0 and dw >= 0:
                            runtime += dr
                            wait += dw
                            observed += 1
                except (OSError, ValueError, IndexError):
                    continue
        self.previous_tasks = tasks
        # This is cumulative runnable scheduling delay, NOT max receiver/IMU age.
        wait_fraction = wait / (runtime + wait) if observed and runtime + wait > 0 else (0.0 if observed else None)
        return {"sample_seconds": elapsed, **usage, "control_active": bool(pids),
                "control_process_count": len(pids), "control_wait_fraction": wait_fraction,
                "control_runtime_delta_ns": runtime, "control_wait_delta_ns": wait,
                "control_threads_observed": observed, "robot_freshness_telemetry_available": False}


def daemon_state(config, proc_root=Path("/proc")):
    try:
        state = json.loads((Path(config["state_dir"]) / "status.json").read_text())
        age = time.monotonic() - float(state["updated_monotonic"])
        fresh = (state["boot_id"] == boot_id(proc_root) and 0 <= age <= max(5.0, config["interval_seconds"] * 5) and
                 str(state["daemon_start_ticks"]) == process_start(int(state["daemon_pid"]), proc_root) and
                 state.get("running") is True)
        return {"fresh": fresh, "age_seconds": age, "state": state}
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        return {"fresh": False, "age_seconds": None, "state": None}


def snapshot(config):
    if config is None:
        return {"installed": False, "enrollment_ready": False, "daemon_fresh": False,
                "policy": "nice_fallback", "nice_minimums": dict(FALLBACK_NICE)}
    groups = Groups(config)
    result = {"installed": True, "policy": "cgroup_v1", "uid": config["uid"], "cgroup_root": str(groups.root),
              "enrollment_ready": False, "robot_freshness_telemetry_available": False}
    daemon = daemon_state(config)
    result.update(daemon_fresh=daemon["fresh"], daemon_age_seconds=daemon["age_seconds"], daemon=daemon["state"])
    try:
        groups.validate()
        result["groups"] = groups.details()
        result["enrollment_ready"] = True
    except (OSError, ValueError, SchedulerError) as error:
        result["error"] = str(error)
    return result


def emit(event, **data):
    print(json.dumps(dict(event=event, time=time.time(), **data), ensure_ascii=False, sort_keys=True), flush=True)


def save_state(config, state):
    directory = Path(config["state_dir"])
    temporary = directory / (".status-" + str(os.getpid()) + ".tmp")
    try:
        fd = os.open(str(temporary), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
        with os.fdopen(fd, "w") as stream:
            json.dump(state, stream, ensure_ascii=False, sort_keys=True)
            stream.write("\n")
        os.replace(str(temporary), str(directory / "status.json"))
    finally:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass


def run_daemon(config):
    if os.getuid() != config["uid"]:
        raise SchedulerError("daemon 必须以配置中的普通用户运行")
    with (Path(config["state_dir"]) / "daemon.lock").open("a") as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SchedulerError("动态调度后台已在运行")
        _run_daemon_locked(config)


def _run_daemon_locked(config):
    if os.getuid() != config["uid"]:
        raise SchedulerError("daemon 必须以配置中的普通用户运行")
    groups = Groups(config)
    groups.join("background", os.getpid())
    groups.set_profile("normal")
    policy = Policy(config, time.monotonic())
    sampler = Sampler(groups)
    stopping = [False]

    def stop(_signum, _frame):
        stopping[0] = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    identity = {"daemon_pid": os.getpid(), "daemon_start_ticks": process_start(os.getpid()), "boot_id": boot_id()}
    emit("started", profile="normal", shares=NORMAL)
    state = {}
    try:
        while not stopping[0]:
            began = time.monotonic()
            metrics = sampler.sample()
            if policy.update(metrics, began):
                groups.set_profile(policy.profile)
                emit("profile_changed", profile=policy.profile, shares=PROFILES[policy.profile], metrics=metrics)
            # Restore unexpected share changes without changing placement or quotas.
            groups.set_profile(policy.profile)
            state = dict(identity, running=True, profile=policy.profile, metrics=metrics,
                         updated_monotonic=time.monotonic(), updated_unix=time.time(), groups=groups.details())
            save_state(config, state)
            remaining = config["interval_seconds"] - (time.monotonic() - began)
            if remaining > 0:
                time.sleep(remaining)
    finally:
        try:
            groups.set_profile("normal")
            state.update(identity, running=False, profile="normal", updated_monotonic=time.monotonic(), updated_unix=time.time())
            save_state(config, state)
            emit("stopped", profile="normal")
        except (OSError, ValueError, SchedulerError) as error:
            emit("cleanup_failed", error=str(error))
            raise SchedulerError("停止时恢复默认权重失败: " + str(error)) from error


def enroll(config, role, pid, parent=False):
    if config is None:
        nice = apply_nice_fallback(role, pid, parent)
        print("[CPU 调度] cgroup v1 未启用：角色 {} 使用 nice={}。".format(role, nice),
              file=sys.stderr, flush=True)
        return
    Groups(config).join(role, pid, parent=parent)
    if not daemon_state(config)["fresh"]:
        print("[CPU 调度] 已归组，但后台调节状态不新鲜；当前 cpu.shares 仍由内核执行。请检查调度服务。", file=sys.stderr, flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    commands = parser.add_subparsers(dest="action", required=True)
    roles = (*NORMAL, "radar")
    join = commands.add_parser("join", help="将调用此命令的父进程加入角色")
    join.add_argument("role", choices=roles)
    join.add_argument("--pid", required=True, type=int)
    run = commands.add_parser("run", help="归组后原位 exec 命令")
    run.add_argument("role", choices=roles)
    run.add_argument("command", nargs=argparse.REMAINDER)
    commands.add_parser("prepare", help="管理员准备并委派 CPU v1 资源组")
    commands.add_parser("daemon", help="普通用户运行动态权重调节")
    status_parser = commands.add_parser("status")
    status_parser.add_argument("--json", action="store_true")
    status_parser.add_argument("--sample-seconds", type=float, metavar="SECONDS",
                               help="采样总 CPU 和各核心忙碌比例（0.2 到 10 秒）")
    args = parser.parse_args(argv)
    if args.action in ("join", "run") and args.role == "radar":
        args.role = "localization"
    if args.action == "status" and args.sample_seconds is not None and not 0.2 <= args.sample_seconds <= 10:
        status_parser.error("--sample-seconds 必须在 0.2 到 10 秒之间")
    try:
        config = load_config(args.config)
        if args.action == "status":
            result = snapshot(config)
            if args.sample_seconds is not None:
                result["cpu_sample"] = sample_cpu_usage(args.sample_seconds)
            print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
            return 0 if not result["installed"] or result["enrollment_ready"] else 1
        if args.action == "join":
            if args.pid != os.getppid():
                raise SchedulerError("join 只允许指定直接父进程 PID")
            enroll(config, args.role, args.pid, parent=True)
        elif args.action == "run":
            command = args.command[1:] if args.command[:1] == ["--"] else args.command
            if not command:
                raise SchedulerError("run 需要提供命令")
            enroll(config, args.role, os.getpid())
            os.execvp(command[0], command)
        else:
            if config is None:
                raise SchedulerError("调度配置尚未安装")
            if args.action == "prepare":
                Groups(config).prepare()
            elif args.action == "daemon":
                run_daemon(config)
        return 0
    except (OSError, ValueError, SchedulerError) as error:
        print("[CPU 调度] " + str(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
