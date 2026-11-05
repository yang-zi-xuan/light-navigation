#!/usr/bin/env python3
"""Record the running phone GPS ROS topics with rosbag2."""
from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import signal
import shutil
import subprocess
import sys


TOPICS = (
    "/sensors/phone/gps/fix",
    "/sensors/phone/gps/status",
)
REPO_ROOT = Path(__file__).resolve().parent.parent


def main() -> int:
    default_output = REPO_ROOT / "data" / (
        "phone_gps_" + datetime.now().astimezone().strftime("%Y%m%d_%H%M%S")
    )
    parser = argparse.ArgumentParser(
        description="录制正在运行的手机 GPS ROS topic，使用 rosbag2 保存"
    )
    parser.add_argument(
        "--output", "-o", type=Path, default=default_output,
        help="rosbag2 输出目录（默认项目根目录/data/phone_gps_时间戳）",
    )
    args = parser.parse_args()

    ros2 = shutil.which("ros2")
    if not ros2:
        print("错误：找不到 ros2。请先加载 ROS 2 和 Unitree 环境。", file=sys.stderr)
        return 1
    output = args.output.expanduser()
    if output.exists():
        print(f"错误：输出路径已存在：{output}", file=sys.stderr)
        return 1
    output.parent.mkdir(parents=True, exist_ok=True)

    command = [ros2, "bag", "record", "-o", str(output), *TOPICS]
    print("录制手机 GPS topic：" + ", ".join(TOPICS), flush=True)
    print(f"保存位置：{output}", flush=True)
    print("按 Ctrl-C 停止并完成保存。", flush=True)
    try:
        recorder = subprocess.Popen(command, start_new_session=True)
    except KeyboardInterrupt:
        return 0
    except OSError as exc:
        print(f"启动 rosbag2 失败：{exc}", file=sys.stderr)
        return 1
    try:
        return recorder.wait()
    except KeyboardInterrupt:
        recorder.send_signal(signal.SIGINT)
        try:
            return recorder.wait()
        except KeyboardInterrupt:
            recorder.terminate()
            return recorder.wait()


if __name__ == "__main__":
    raise SystemExit(main())
