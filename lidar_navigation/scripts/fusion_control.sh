#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
action="${1:-start}"
if [[ "$action" == build ]]; then
  cd "$ROOT"
  exec bash scripts/build_g1_workspace.sh
fi
if [[ ! -f "$ROOT/install/setup.bash" ]]; then
  echo "请先构建本工作区：bash $ROOT/scripts/fusion_control.sh build" >&2
  exit 1
fi
set +u
source /opt/ros/foxy/setup.bash
source "${G1_DDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
source "$ROOT/install/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${G1_DDS_CONFIG:-$HOME/cyclonedds_ws/cyclonedds.xml}"
export ROS_DOMAIN_ID="${G1_ROS_DOMAIN_ID:-0}"
case "$action" in
  start)
    if (( $# > 2 )); then
      echo "用法：$0 start [--actuate]" >&2; exit 2
    fi
    actuate=false
    if [[ "${2:-}" == --actuate ]]; then
      actuate=true
    elif [[ -n "${2:-}" ]]; then
      echo "不支持的参数：$2" >&2; exit 2
    fi
    # Hold the existing startup lock before touching any other radar. A second
    # invocation must never tear down the first invocation's live map.
    exec 9>"/tmp/longan-lidar-fusion-${UID}.lock"
    if ! flock -n 9; then
      echo "本工作区雷达已启动，保留现有地图；请在原终端退出后再启动。" >&2
      exit 1
    fi
    python3 - <<'PY'
from pathlib import Path
import os
conflicts = []
for process in Path('/proc').iterdir():
    if not process.name.isdigit() or int(process.name) == os.getpid():
        continue
    try:
        argv = [s.decode(errors='replace') for s in (process/'cmdline').read_bytes().split(b'\0') if s]
        if not argv:
            continue
        if 'agent_harness.ros_sensor_bridge' in argv:
            environment = (process/'environ').read_bytes().split(b'\0')
            if b'VLN_MOTION_BACKEND=lidar' not in environment:
                conflicts.append(process.name)
    except (OSError, ValueError):
        continue
if conflicts:
    raise SystemExit('直控 Astra 仍在运行，请先停止直控任务。PID: '+','.join(conflicts))
PY
    python3 "$ROOT/scripts/radar_process_guard.py"
    # Foreground launch: Ctrl+C shuts down only this owned process tree.
    exec ros2 launch g1_navigation_bringup fusion.launch.py "actuate:=$actuate"
    ;;
  pause|stop) exec ros2 service call /g1/navigation/pause std_srvs/srv/Trigger '{}' ;;
  resume) exec ros2 service call /g1/navigation/resume std_srvs/srv/Trigger '{}' ;;
  status) exec ros2 topic echo /g1/navigation/state ;;
  *) echo "用法：$0 {build|start [--actuate]|pause|stop|resume|status}" >&2; exit 2 ;;
esac
