"""Independent read and rosbag2 record commands for normalized sensor streams."""
from __future__ import annotations

import argparse
import math
import os
import signal
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Dict, Iterable, Optional

import rclpy

from .client import SensorHubClient
from .config import active_streams, load_yaml, repo_root


from .recording import STREAM_TOPICS, default_output

STREAM_NODES: Dict[str, tuple[str, ...]] = {
    "pocket3_image": ("pocket3_node",),
    "pocket3_image_hd": ("pocket3_node",),
    "pocket3_image_low": ("pocket3_node",),
    "pocket3_state": ("pocket3_node",),
    "pocket4_image_hd": ("pocket4_node",),
    "pocket4_image_low": ("pocket4_node",),
    "pocket4_state": ("pocket4_node",),
    "phone_image": ("phone_camera_node",),
    "phone_image_hd": ("phone_camera_node",),
    "phone_gps": ("phone_gps_node",),
    "g1_joint_states": ("g1_node",),
    "g1_imu": ("g1_node",),
    "livox_points": ("livox_node",),
    "livox_imu": ("livox_node",),
    "depth_image": ("realsense_node",),
    "realsense_color": ("realsense_node",),
    "realsense_imu": ("realsense_node",),
    "odometry": ("odometry_node",),
}
ROS_NODE_NAMES = {
    "pocket3_node": "pocket3_node",
    "pocket4_node": "pocket4_node",
    "phone_camera_node": "phone_camera_node",
    "phone_gps_node": "phone_gps_node",
    "g1_node": "g1_sensor_node",
    "livox_node": "livox_sensor_node",
    "realsense_node": "realsense_sensor_node",
    "odometry_node": "odometry_sensor_node",
    "buffer_manager": "sensor_buffer_manager",
}
BUFFER_NODE = "sensor_buffer_manager"


def _node_is_running(executable: str, names: set[str]) -> bool:
    """Recognize standalone defaults and the names set by the total launch."""
    aliases = {executable, ROS_NODE_NAMES.get(executable, executable)}
    return bool(aliases.intersection(names))


def _stamp(snapshot: Any) -> str:
    return "sensor_ns={} receive_ns={} seq={} age={:.3f}s valid={}".format(
        snapshot.sensor_timestamp_ns,
        snapshot.receive_timestamp_ns,
        snapshot.sequence,
        snapshot.age_seconds,
        snapshot.valid,
    )


def _summary(data: Any) -> str:
    name = data.__class__.__name__
    if hasattr(data, "width") and hasattr(data, "height") and hasattr(data, "encoding"):
        return "{} {}x{} encoding={} step={}".format(
            name, data.width, data.height, data.encoding, data.step
        )
    if name == "PointCloud2":
        fields = ",".join(field.name for field in data.fields)
        return "{} width={} height={} point_step={} fields={}".format(
            name, data.width, data.height, data.point_step, fields
        )
    if name == "NavSatFix":
        return "{} latitude={} longitude={} altitude={} status={}".format(
            name, data.latitude, data.longitude, data.altitude, data.status.status
        )
    if name == "JointState":
        return "{} joints={} names={}".format(name, len(data.name), len(data.position))
    if name == "Imu":
        return "{} angular=({:.4g},{:.4g},{:.4g}) linear=({:.4g},{:.4g},{:.4g})".format(
            name,
            data.angular_velocity.x,
            data.angular_velocity.y,
            data.angular_velocity.z,
            data.linear_acceleration.x,
            data.linear_acceleration.y,
            data.linear_acceleration.z,
        )
    if name == "Odometry":
        p = data.pose.pose.position
        return "{} position=({:.4g},{:.4g},{:.4g}) frame={} child={}".format(
            name, p.x, p.y, p.z, data.header.frame_id, data.child_frame_id
        )
    return name


def _node_names(ros2: str) -> set[str]:
    try:
        result = subprocess.run(
            [ros2, "node", "list"], capture_output=True, text=True, timeout=4.0
        )
        if result.returncode == 0:
            return {line.strip().lstrip("/") for line in result.stdout.splitlines() if line.strip()}
    except (OSError, subprocess.TimeoutExpired) as error:
        raise RuntimeError("Cannot inspect existing ROS nodes; no adapters were started") from error
    raise RuntimeError("Cannot inspect existing ROS nodes; no adapters were started")


def _start_stream_nodes(stream: str, ros2: str, startup_timeout: float = 30.0, config_path=None):
    """Start only missing local adapter/buffer nodes and return owned processes."""
    config_path = Path(config_path) if config_path else repo_root() / "sensor_hub" / "config" / "sensors.yaml"
    config = load_yaml(config_path)
    streams = active_streams(config)
    if stream not in streams:
        raise RuntimeError("数据流 %s 在当前配置中已禁用；需要时用 --config 指定完整配置" % stream)
    if streams[stream].get("buffer", {}).get("enabled", True) is False:
        raise RuntimeError("图像已绕过 buffer；请直接订阅 " + streams[stream]["input_topic"])
    node_executables = list(STREAM_NODES[stream])
    processes = []
    names = _node_names(ros2)
    services = _service_names(ros2)
    if not _node_is_running("buffer_manager", names) and "/sensors/buffer/get" not in services:
        node_executables.append("buffer_manager")
    try:
        for executable in node_executables:
            node_name = ROS_NODE_NAMES.get(executable, executable)
            if _node_is_running(executable, names):
                continue
            process = subprocess.Popen(
                [ros2, "run", "sensor_hub", executable, "--config", str(config_path)],
                start_new_session=True,
            )
            processes.append(process)
            names.add(node_name)
        deadline = time.monotonic() + startup_timeout
        while time.monotonic() < deadline:
            if any(process.poll() is not None for process in processes):
                raise RuntimeError("sensor_hub adapter or buffer_manager exited during startup")
            if "/sensors/buffer/get" in _service_names(ros2):
                return processes
            time.sleep(0.5)
        raise RuntimeError("timeout waiting for /sensors/buffer/get; check ROS environment and external topics")
    except BaseException:
        _stop_owned_processes(processes)
        raise


def _service_names(ros2: str) -> set[str]:
    try:
        result = subprocess.run(
            [ros2, "service", "list"], capture_output=True, text=True, timeout=3.0
        )
        if result.returncode == 0:
            return {line.strip() for line in result.stdout.splitlines() if line.strip()}
    except (OSError, subprocess.TimeoutExpired):
        pass
    return set()


def _stop_owned_processes(processes) -> None:
    for process in reversed(processes):
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    for process in reversed(processes):
        if process.poll() is None:
            try:
                process.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    process.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    process.wait(timeout=2.0)


def read_stream(stream: str, argv: Optional[Iterable[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="读取 sensor_hub 的 {} 流".format(stream))
    parser.add_argument("--once", action="store_true", help="读取一条样本后退出")
    parser.add_argument("--hz", type=float, default=5.0, help="持续读取查询频率")
    parser.add_argument("--max-age", type=float, default=None, help="只接受指定秒数内的样本")
    parser.add_argument("--timeout", type=float, default=30.0, help="等待首条样本的秒数")
    parser.add_argument("--config", type=Path, default=None, help="指定 sensors.yaml；遵守流和驱动开关")
    args = parser.parse_args(list(argv) if argv is not None else None)
    if (not math.isfinite(args.hz) or args.hz <= 0
            or not math.isfinite(args.timeout) or args.timeout < 0
            or (args.max_age is not None and (not math.isfinite(args.max_age) or args.max_age < 0))):
        parser.error("hz 必须大于 0，timeout/max-age 必须不小于 0")
    ros2 = shutil.which("ros2")
    if not ros2:
        print("错误：找不到 ros2，请先 source ROS 2/Unitree 环境。", file=sys.stderr)
        return 1
    try:
        owned_processes = _start_stream_nodes(stream, ros2, max(30.0, args.timeout), args.config)
    except (RuntimeError, OSError, ValueError) as error:
        print(str(error), file=sys.stderr)
        return 2
    initialized = False
    client = None
    try:
        rclpy.init()
        initialized = True
        client = SensorHubClient()
        deadline = time.monotonic() + args.timeout
        last_sequence = None
        while rclpy.ok():
            snapshot = client.latest(stream, max_age_seconds=args.max_age, timeout_sec=min(2.0, max(0.1, args.timeout)))
            if snapshot is not None and snapshot.sequence != last_sequence:
                print("{}: {} | {}".format(stream, _summary(snapshot.data), _stamp(snapshot)), flush=True)
                last_sequence = snapshot.sequence
                if args.once:
                    return 0
            if last_sequence is None and time.monotonic() >= deadline:
                print("等待 {} 数据超时；请先启动总 launch/对应 adapter。".format(stream), file=sys.stderr)
                return 2
            time.sleep(1.0 / args.hz)
    except KeyboardInterrupt:
        return 0
    finally:
        try:
            if client is not None:
                client.destroy_node()
        finally:
            try:
                if initialized:
                    rclpy.shutdown()
            finally:
                _stop_owned_processes(owned_processes)


def _default_record_dir(stream: str) -> Path:
    return default_output(stream)


def record_stream(stream: str, argv: Optional[Iterable[str]] = None) -> int:
    # Backward-compatible Python entry; the passive recorder owns no adapters.
    from .record_cli import main
    return main(["--streams", stream] + (list(argv) if argv is not None else sys.argv[1:]))


def _read_entry(stream: str):
    return lambda args=None: read_stream(stream, args)


def _record_entry(stream: str):
    return lambda args=None: record_stream(stream, args)


read_phone_image = _read_entry("phone_image")
read_pocket3_image = _read_entry("pocket3_image")
read_pocket3_image_hd = _read_entry("pocket3_image_hd")
read_pocket3_image_low = _read_entry("pocket3_image_low")
read_pocket3_state = _read_entry("pocket3_state")
read_pocket4_image_hd = _read_entry("pocket4_image_hd")
read_pocket4_image_low = _read_entry("pocket4_image_low")
read_pocket4_state = _read_entry("pocket4_state")
read_phone_image_hd = _read_entry("phone_image_hd")
read_phone_gps = _read_entry("phone_gps")
read_g1_joint_states = _read_entry("g1_joint_states")
read_g1_imu = _read_entry("g1_imu")
read_livox_points = _read_entry("livox_points")
read_livox_imu = _read_entry("livox_imu")
read_depth_image = _read_entry("depth_image")
read_realsense_color = _read_entry("realsense_color")
read_realsense_imu = _read_entry("realsense_imu")
read_odometry = _read_entry("odometry")
record_phone_image = _record_entry("phone_image")
record_phone_image_hd = _record_entry("phone_image_hd")
record_phone_gps = _record_entry("phone_gps")
record_g1_joint_states = _record_entry("g1_joint_states")
record_g1_imu = _record_entry("g1_imu")
record_livox_points = _record_entry("livox_points")
record_livox_imu = _record_entry("livox_imu")
record_depth_image = _record_entry("depth_image")
record_realsense_color = _record_entry("realsense_color")
record_realsense_imu = _record_entry("realsense_imu")
record_odometry = _record_entry("odometry")
