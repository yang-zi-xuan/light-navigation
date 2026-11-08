"""Passive rosbag recording, stream selection and SQLite finalization checks.

This module imports no ROS client and never starts/stops collection nodes.
"""
from __future__ import annotations

from datetime import datetime
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import threading
import time
from typing import Iterable

import yaml
from .config import active_streams


STREAM_TOPICS = {
    "pocket3_image": ("/sensors/pocket3/image_raw", "/sensors/pocket3/camera_info", "/sensors/pocket3/state", "/sensors/pocket3/status"),
    "pocket3_image_hd": ("/sensors/pocket3/image_hd_raw", "/sensors/pocket3/camera_info_hd", "/sensors/pocket3/state", "/sensors/pocket3/status"),
    "pocket3_image_low": ("/sensors/pocket3/image_low_raw", "/sensors/pocket3/camera_info_low", "/sensors/pocket3/state", "/sensors/pocket3/status"),
    "pocket3_state": ("/sensors/pocket3/state", "/sensors/pocket3/status"),
    "pocket4_image_hd": ("/sensors/pocket4/image_hd_raw", "/sensors/pocket4/camera_info_hd", "/sensors/pocket4/state", "/sensors/pocket4/status"),
    "pocket4_image_low": ("/sensors/pocket4/image_low_raw", "/sensors/pocket4/camera_info_low", "/sensors/pocket4/state", "/sensors/pocket4/status"),
    "pocket4_state": ("/sensors/pocket4/state", "/sensors/pocket4/status"),
    "phone_image": ("/sensors/phone/image_raw", "/sensors/phone/camera_info", "/sensors/phone/status"),
    "phone_image_hd": ("/sensors/phone/image_hd_raw", "/sensors/phone/camera_info_hd", "/sensors/phone/status"),
    "phone_gps": ("/sensors/phone/gps/fix", "/sensors/phone/gps/status"),
    "g1_joint_states": ("/sensors/g1/joint_states", "/sensors/g1/status"),
    "g1_imu": ("/sensors/g1/imu", "/sensors/g1/status"),
    "livox_points": ("/sensors/livox/points", "/sensors/livox/status"),
    "livox_imu": ("/sensors/livox/imu", "/sensors/livox/status"),
    "depth_image": ("/sensors/depth/image_raw", "/sensors/depth/camera_info", "/sensors/realsense/status"),
    "realsense_color": ("/sensors/realsense/color/image_raw", "/sensors/realsense/color/camera_info", "/sensors/realsense/status"),
    "realsense_imu": ("/sensors/realsense/imu", "/sensors/realsense/status"),
    "odometry": ("/sensors/odometry/filtered", "/sensors/odometry/status"),
}


def select_topics(streams: Iterable[str]):
    selected = list(dict.fromkeys(streams))
    if not selected or any(name not in STREAM_TOPICS for name in selected):
        raise ValueError("请选择已知数据流：" + ", ".join(STREAM_TOPICS))
    topics = list(dict.fromkeys(topic for name in selected for topic in STREAM_TOPICS[name]))
    return selected, topics


def expand_topics(topics: Iterable[str]):
    """Preserve a configured whitelist and add known calibration/status topics."""
    expanded = []
    by_primary = {items[0]: items for items in STREAM_TOPICS.values()}
    for topic in topics:
        if not isinstance(topic, str) or not topic.startswith("/") or any(c.isspace() for c in topic):
            raise ValueError("录制话题必须是绝对 ROS 话题名称")
        expanded.extend(by_primary.get(topic, (topic,)))
    if not expanded:
        raise ValueError("录制话题列表不能为空")
    return list(dict.fromkeys(expanded))


def required_streams(config: dict):
    required = []
    for name, spec in active_streams(config).items():
        if name not in STREAM_TOPICS or not spec.get("required", False):
            continue
        driver = (config.get("drivers", {}) or {}).get(spec.get("driver"), {})
        if driver.get("enabled", True) and driver.get("required", True):
            required.append(name)
    return required


def default_output(label: str) -> Path:
    configured = os.environ.get("SENSOR_HUB_DATA_DIR")
    root = Path(__file__).resolve().parents[2]
    if not configured and not (root / "sensor_hub/config/sensors.yaml").is_file():
        raise ValueError("无法定位当前源码目录，请指定 --output 或 SENSOR_HUB_DATA_DIR")
    base = Path(configured) if configured else root / "data"
    return base.expanduser() / (label + "_" + datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f"))


def inspect_bag(output: Path, primary_topics: Iterable[str], required_topics: Iterable[str]):
    """Check closed files and actual counts, including every split DB.

    CDR contents remain untouched; counts do not imply that a GPS fix is valid
    or that images from different devices were synchronized.
    """
    output = output.resolve()
    result = {"errors": [], "warnings": [], "topic_counts": {}, "files": [],
              "message_count": 0, "missing_topics": [], "missing_required_topics": []}
    errors, warnings = result["errors"], result["warnings"]
    try:
        metadata = yaml.safe_load((output / "metadata.yaml").read_text(encoding="utf-8"))
        info = metadata["rosbag2_bagfile_information"]
        if info.get("storage_identifier") != "sqlite3":
            raise ValueError("仅支持 sqlite3 数据包校验")
        paths = info["relative_file_paths"]
        if not isinstance(paths, list) or not paths:
            raise ValueError("metadata 未列出数据文件")
        seen = set()
        for relative in paths:
            if not isinstance(relative, str) or Path(relative).is_absolute():
                raise ValueError("metadata 文件路径必须位于录制目录内")
            path = (output / relative).resolve()
            path.relative_to(output)
            if path in seen or path.suffix != ".db3":
                raise ValueError("metadata 列出重复文件或非 db3 文件")
            seen.add(path)
            if not path.is_file():
                raise ValueError("数据文件不存在：" + relative)
            wal = Path(str(path) + "-wal")
            if wal.exists() and wal.stat().st_size:
                raise ValueError("数据文件仍有未收尾 WAL：" + relative)
            connection = sqlite3.connect(path.as_uri() + "?mode=ro", uri=True, timeout=2.0)
            try:
                checks = connection.execute("PRAGMA quick_check").fetchall()
                if checks != [("ok",)]:
                    raise ValueError("SQLite 完整性检查失败：" + relative)
                rows = connection.execute(
                    "SELECT topics.name, COUNT(messages.id) FROM topics LEFT JOIN messages "
                    "ON topics.id=messages.topic_id GROUP BY topics.id, topics.name"
                ).fetchall()
                count = connection.execute("SELECT COUNT(*) FROM messages").fetchone()[0]
                if sum(row[1] for row in rows) != count:
                    raise ValueError("发现没有关联话题的消息：" + relative)
                for name, topic_count in rows:
                    result["topic_counts"][name] = result["topic_counts"].get(name, 0) + topic_count
                result["message_count"] += count
                result["files"].append(relative)
            finally:
                connection.close()
        if info.get("message_count") != result["message_count"]:
            errors.append("metadata 消息数与 SQLite 实际消息数不一致")
    except (OSError, ValueError, TypeError, KeyError, AttributeError, sqlite3.Error, yaml.YAMLError) as error:
        errors.append("数据包校验失败：" + str(error))
    counts = result["topic_counts"]
    result["missing_topics"] = [topic for topic in primary_topics if counts.get(topic, 0) == 0]
    result["missing_required_topics"] = [topic for topic in required_topics if counts.get(topic, 0) == 0]
    if result["missing_required_topics"]:
        errors.append("选定的必需话题未录到数据：" + ", ".join(result["missing_required_topics"]))
    if result["message_count"] == 0:
        errors.append("没有录到任何消息")
    elif primary_topics and not any(counts.get(topic, 0) for topic in primary_topics):
        errors.append("没有录到选定数据话题，关联状态不能代替采集数据")
    optional = [topic for topic in result["missing_topics"] if topic not in result["missing_required_topics"]]
    if optional:
        warnings.append("以下可选数据未录到：" + ", ".join(optional))
    result["ok"] = not errors
    return result


def _send_signal(process, signum):
    # The child always owns a fresh process group. Never signal the parent
    # shell, collection nodes, a ROS node name, or an external publisher.
    if process.poll() is None:
        try:
            if os.name == "posix":
                os.killpg(process.pid, signum)
            elif signum == signal.SIGINT:
                process.send_signal(signal.CTRL_BREAK_EVENT)
            elif signum == signal.SIGTERM:
                process.terminate()
            else:
                process.kill()
        except ProcessLookupError:
            pass


@contextmanager
def _finalizing():
    handlers = {}
    if threading.current_thread() is threading.main_thread():
        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.getsignal(signum)
            signal.signal(signum, signal.SIG_IGN)
    try:
        yield
    finally:
        for signum, handler in handlers.items():
            signal.signal(signum, handler)


def stop_recorder(process, timeout: float):
    """Bound every wait; return False if graceful finalization was exceeded."""
    # Repeated Ctrl-C/launch SIGTERM must not interrupt the bounded flush path.
    with _finalizing():
        return _stop_recorder(process, timeout)


def _stop_recorder(process, timeout: float):
    if process.poll() is not None:
        return True
    _send_signal(process, signal.SIGINT)
    try:
        process.wait(timeout=timeout)
        return True
    except subprocess.TimeoutExpired:
        _send_signal(process, signal.SIGTERM)
    try:
        process.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        _send_signal(process, getattr(signal, "SIGKILL", signal.SIGTERM))
        process.wait(timeout=2.0)
    return False


def run_recording(ros2: str, output: Path, topics: list, primary_topics: list,
                  required_topics: list, *, seconds=0.0, max_bag_size_mb=1024,
                  min_free_mb=1024.0, stop_timeout=15.0, qos_path=None):
    """Run a passive subscriber and write an independently verified report."""
    for name, number, allow_zero in (("seconds", seconds, True), ("min_free_mb", min_free_mb, True),
                                      ("stop_timeout", stop_timeout, False)):
        if not math.isfinite(number) or number < 0 or not allow_zero and number == 0:
            raise ValueError(name + " 必须是有效的非负数，停止超时必须大于零")
    if isinstance(max_bag_size_mb, bool) or not isinstance(max_bag_size_mb, int) or max_bag_size_mb < 1:
        raise ValueError("max_bag_size_mb 必须是正整数")
    topics = expand_topics(topics)
    output = output.expanduser().resolve()
    if output.exists():
        raise ValueError("输出目录已存在，拒绝覆盖：" + str(output))
    if qos_path is not None and not Path(qos_path).is_file():
        raise ValueError("QoS 配置不存在：" + str(qos_path))
    output.parent.mkdir(parents=True, exist_ok=True)
    minimum = min_free_mb * 1024 * 1024
    if shutil.disk_usage(output.parent).free < minimum:
        raise ValueError("可用磁盘空间低于保留门槛，未启动录制")
    command = [ros2, "bag", "record", "--storage", "sqlite3", "-o", str(output),
               "--max-bag-size", str(max_bag_size_mb * 1024 * 1024)]
    if qos_path is not None:
        command += ["--qos-profile-overrides-path", str(Path(qos_path).resolve())]
    command += topics
    print("录制目录：" + str(output), flush=True)
    print("仅订阅已运行的话题；Ctrl-C 停止本次录制，不停止采集。", flush=True)
    started = time.monotonic()
    report = {"output": str(output), "topics": topics, "primary_topics": primary_topics,
              "required_topics": required_topics, "command": command,
              "started_at": datetime.now().astimezone().isoformat(),
              "stop_reason": None, "forced_stop": False, "returncode": None,
              "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "0")}
    options = {"start_new_session": True} if os.name == "posix" else {
        "creationflags": subprocess.CREATE_NEW_PROCESS_GROUP}
    process = subprocess.Popen(command, **options)
    controller_errors = []
    try:
        while process.poll() is None:
            if seconds and time.monotonic() - started >= seconds:
                report["stop_reason"] = "duration"
                break
            if shutil.disk_usage(output.parent).free < minimum:
                report["stop_reason"] = "disk_low"
                controller_errors.append("可用磁盘空间低于门槛，提前停止")
                break
            try:
                process.wait(timeout=min(0.5, max(0.01, seconds - (time.monotonic() - started))) if seconds else 0.5)
            except subprocess.TimeoutExpired:
                pass
    except KeyboardInterrupt:
        report["stop_reason"] = "interrupted"
    except Exception as error:
        report["stop_reason"] = "controller_error"
        controller_errors.append(str(error))
    finally:
        try:
            report["forced_stop"] = not stop_recorder(process, stop_timeout)
        except (OSError, subprocess.TimeoutExpired) as error:
            report["forced_stop"] = True
            controller_errors.append("录制进程清理失败：" + str(error))
    report["returncode"] = process.returncode
    report["stop_reason"] = report["stop_reason"] or "process_exit"
    if report["forced_stop"]:
        controller_errors.append("录制未在宽限期内正常收尾")
    # Foxy may return 2 or a negative signal status after an intentional SIGINT.
    # Exit status alone never proves success: every resulting DB is checked.
    if report["stop_reason"] == "process_exit" and process.returncode != 0:
        controller_errors.append("录制进程异常退出：" + str(process.returncode))
    elif process.returncode not in (0, 2, -signal.SIGINT, 128 + signal.SIGINT):
        controller_errors.append("录制进程退出码异常：" + str(process.returncode))
    report["validation"] = inspect_bag(output, primary_topics, required_topics)
    auxiliary = [topic for topic in topics if topic not in primary_topics]
    missing_auxiliary = [topic for topic in auxiliary if report["validation"]["topic_counts"].get(topic, 0) == 0]
    report["validation"]["missing_auxiliary_topics"] = missing_auxiliary
    if missing_auxiliary:
        report["validation"]["warnings"].append("以下关联参数/状态话题未录到：" + ", ".join(missing_auxiliary))
    report["validation"]["errors"].extend(controller_errors)
    report["validation"]["ok"] = not report["validation"]["errors"]
    report["finished_at"] = datetime.now().astimezone().isoformat()
    report["elapsed_seconds"] = round(time.monotonic() - started, 3)
    report["status"] = ("failed" if not report["validation"]["ok"] else
                        "completed_with_gaps" if report["validation"]["warnings"] else "completed")
    if output.is_dir():
        temporary = output / ".recording_report.json.tmp"
        temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        temporary.replace(output / "recording_report.json")
    for message in report["validation"]["errors"] + report["validation"]["warnings"]:
        print(message, flush=True)
    print("录制结果：{}，实际消息数 {}".format(report["status"], report["validation"]["message_count"]), flush=True)
    return 0 if report["validation"]["ok"] else 2
