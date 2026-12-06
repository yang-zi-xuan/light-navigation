#!/usr/bin/env bash
# ROS Foxy setup scripts reference optional environment variables that may
# legitimately be unset, so do not enable Bash nounset while sourcing them.
set -eo pipefail

# One-command entry point for the complete sensor_hub collection stack.
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
export SENSOR_HUB_REPO_ROOT="$ROOT_DIR"

if [[ "${SENSOR_HUB_SKIP_UNITREE_SETUP:-0}" != "1" ]]; then
    UNITREE_SETUP="${UNITREE_ROS2_SETUP:-/home/unitree/unitree_ros2/setup_default.sh}"
    if [[ ! -f "$UNITREE_SETUP" ]]; then
        echo "找不到 Unitree ROS 2 环境脚本：$UNITREE_SETUP" >&2
        echo "如已手动加载 ROS 环境，可设置 SENSOR_HUB_SKIP_UNITREE_SETUP=1" >&2
        exit 1
    fi
    # shellcheck disable=SC1090
    source "$UNITREE_SETUP"
fi

SENSOR_SETUP="${G1_SENSOR_HUB_SETUP:-$ROOT_DIR/install/local_setup.bash}"
if [[ ! -f "$SENSOR_SETUP" ]]; then
    echo "找不到 sensor_hub overlay，请先构建：" >&2
    echo "  colcon build --base-paths sensor_hub_msgs sensor_hub --symlink-install" >&2
    exit 1
fi

# shellcheck disable=SC1091
source "$SENSOR_SETUP"

command -v ros2 >/dev/null 2>&1 || { echo "找不到 ros2，请检查 ROS 环境。" >&2; exit 1; }
ROS_DOMAIN="${ROS_DOMAIN_ID:-0}"
if ! [[ "$ROS_DOMAIN" =~ ^[0-9]{1,3}$ ]] || (( 10#$ROS_DOMAIN > 232 )); then
    echo "ROS_DOMAIN_ID 必须是 0–232 的整数。" >&2
    exit 2
fi
export ROS_DOMAIN_ID=$((10#$ROS_DOMAIN))
case "${SENSOR_HUB_REPLACE_EXISTING:-0}" in
    0|1) ;;
    *) echo "SENSOR_HUB_REPLACE_EXISTING 必须是 0 或 1。" >&2; exit 2 ;;
esac
for argument in "$@"; do
    case "$argument" in
        -h|--help|-s|--show-args|--show-arguments|--print-description)
            exec ros2 launch sensor_hub sensor_hub.launch.py "$@" ;;
    esac
done

CONFIG_PATH="$ROOT_DIR/sensor_hub/config/sensors.yaml"
external_pockets=false
for argument in "$@"; do
    [[ "$argument" != config:=* ]] || CONFIG_PATH="${argument#config:=}"
    [[ "$argument" != external_pockets:=* ]] || external_pockets="${argument#external_pockets:=}"
done
if [[ "${SENSOR_HUB_REPLACE_EXISTING:-0}" == 1 ]]; then
    # Validate the selected YAML before touching a healthy collection instance.
    PYTHONPATH="$ROOT_DIR/sensor_hub${PYTHONPATH:+:$PYTHONPATH}" python3 - "$CONFIG_PATH" <<'PY'
import sys
from sensor_hub.config import load_yaml
load_yaml(sys.argv[1])
PY
fi

# Serialize detection/shutdown/start across entrypoints. Descriptor 9 remains
# held by ROS for its lifetime; descriptor 8 only protects the transition.
if ! command -v flock >/dev/null 2>&1; then
    echo "找不到 flock，无法保证采集单实例启动。" >&2
    exit 1
fi
LOCK_DIR="${XDG_RUNTIME_DIR:-/tmp}/sensor-hub-${UID}"
mkdir -p -- "$LOCK_DIR"
chmod 700 -- "$LOCK_DIR"
exec 8>"$LOCK_DIR/start-${ROS_DOMAIN_ID}.lock"
if ! flock -w 30 8; then
    echo "同一 ROS domain 的采集正在切换，本次未启动。" >&2
    exit 73
fi
GUARD_FLAGS=(--domain "$ROS_DOMAIN_ID" --config "$CONFIG_PATH")
if [[ "$external_pockets" == true ]]; then
    GUARD_FLAGS+=(--external-pockets)
fi
if [[ "${SENSOR_HUB_REPLACE_EXISTING:-0}" == 0 ]]; then
    GUARD_FLAGS+=(--check-only)
fi
python3 "$ROOT_DIR/sensor_hub/scripts/collection_process_guard.py" "${GUARD_FLAGS[@]}"
exec 9>"$LOCK_DIR/collection-${ROS_DOMAIN_ID:-0}.lock"
if ! flock -n -E 73 9; then
    echo "该 ROS domain 已有 sensor_hub 采集在运行，请先使用原窗口或停止旧采集。" >&2
    exit 73
fi
cd "$ROOT_DIR"
# Release the transition lock atomically with exec, so another starter cannot
# inspect this shell between unlocking and becoming the identifiable ROS launch.
exec python3 -c '
import fcntl, os, sys
fcntl.fcntl(8, fcntl.F_SETFD, fcntl.fcntl(8, fcntl.F_GETFD) | fcntl.FD_CLOEXEC)
os.execvp("ros2", ["ros2", "launch", "sensor_hub", "sensor_hub.launch.py", *sys.argv[1:]])
' "$@"
