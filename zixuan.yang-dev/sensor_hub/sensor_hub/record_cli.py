"""Unified passive recorder for one, multiple, or all normalized streams."""
from __future__ import annotations

import argparse
from pathlib import Path
import shutil
import signal
import sys
import threading

from .config import active_streams, load_yaml
from .recording import STREAM_TOPICS, default_output, expand_topics, required_streams, run_recording, select_topics


def _interrupt(*_):
    raise KeyboardInterrupt


def main(argv=None):
    parser = argparse.ArgumentParser(description="实时录制已有 sensor_hub 话题，不启动/停止采集节点")
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument("--streams", nargs="+", help="单选/多选流名称，支持空格或逗号分隔")
    selection.add_argument("--all", action="store_true", help="录制配置中已启用的标准流")
    selection.add_argument("--topics", nargs="+", help="显式话题白名单，自动补充已知相机参数/状态")
    parser.add_argument("--config", type=Path, help="--all 使用的 sensors.yaml")
    parser.add_argument("--output", "-o", type=Path)
    parser.add_argument("--seconds", type=float, default=0.0, help="0 表示持续到 Ctrl-C")
    parser.add_argument("--max-bag-size-mb", type=int, default=1024)
    parser.add_argument("--min-free-mb", type=float, default=1024.0, help="磁盘剩余空间保留门槛")
    parser.add_argument("--stop-timeout", type=float, default=15.0)
    parser.add_argument("--qos-profile-overrides-path", type=Path)
    args = parser.parse_args(argv)
    previous_term = None
    try:
        if args.all:
            config_path = args.config or Path(__file__).resolve().parents[1] / "config/sensors.yaml"
            if not config_path.is_file() and args.config is None:
                from ament_index_python.packages import get_package_share_directory
                config_path = Path(get_package_share_directory("sensor_hub")) / "config/sensors.yaml"
            config = load_yaml(config_path)
            selected, topics = select_topics(name for name in active_streams(config) if name in STREAM_TOPICS)
            required = [STREAM_TOPICS[name][0] for name in required_streams(config)]
            label = "all"
        elif args.streams:
            names = [name for item in args.streams for name in item.split(",") if name]
            selected, topics = select_topics(names)
            required = [STREAM_TOPICS[name][0] for name in selected]
            label = selected[0] if len(selected) == 1 else "multi"
        else:
            selected = []
            topics = expand_topics(args.topics)
            required = list(dict.fromkeys(args.topics))
            label = "topics"
        primary = [STREAM_TOPICS[name][0] for name in selected] if selected else required
        ros2 = shutil.which("ros2")
        if not ros2:
            raise ValueError("找不到 ros2，请先加载开发目录自己的 ROS 环境")
        if threading.current_thread() is threading.main_thread():
            previous_term = signal.getsignal(signal.SIGTERM)
            signal.signal(signal.SIGTERM, _interrupt)
        return run_recording(
            ros2, args.output or default_output(label), topics, primary, required,
            seconds=args.seconds, max_bag_size_mb=args.max_bag_size_mb,
            min_free_mb=args.min_free_mb, stop_timeout=args.stop_timeout,
            qos_path=args.qos_profile_overrides_path,
        )
    except (OSError, ValueError, ImportError) as error:
        print("录制失败：" + str(error), file=sys.stderr)
        return 2
    finally:
        if previous_term is not None:
            signal.signal(signal.SIGTERM, previous_term)


def _entry(stream):
    def record(argv=None):
        return main(["--streams", stream] + (list(argv) if argv is not None else sys.argv[1:]))
    return record


for _stream in STREAM_TOPICS:
    globals()["record_" + _stream] = _entry(_stream)


if __name__ == "__main__":
    raise SystemExit(main())
