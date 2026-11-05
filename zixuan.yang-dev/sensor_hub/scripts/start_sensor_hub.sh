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

if [[ ! -f "$ROOT_DIR/install/local_setup.bash" ]]; then
    echo "找不到 sensor_hub overlay，请先构建：" >&2
    echo "  colcon build --base-paths sensor_hub_msgs sensor_hub --symlink-install" >&2
    exit 1
fi

# shellcheck disable=SC1091
source "$ROOT_DIR/install/local_setup.bash"

# Serialize normal launch entrypoints across worktrees in the same ROS domain.
# The launch process inherits descriptor 9 and retains the lock for its lifetime.
if ! command -v flock >/dev/null 2>&1; then
    echo "找不到 flock，无法保证采集单实例启动。" >&2
    exit 1
fi
LOCK_DIR="${XDG_RUNTIME_DIR:-/tmp}/sensor-hub-${UID}"
mkdir -p -- "$LOCK_DIR"
chmod 700 -- "$LOCK_DIR"
exec 9>"$LOCK_DIR/collection-${ROS_DOMAIN_ID:-0}.lock"
if ! flock -n -E 73 9; then
    echo "该 ROS domain 已有 sensor_hub 采集在运行，请先使用原窗口或停止旧采集。" >&2
    exit 73
fi
cd "$ROOT_DIR"
exec ros2 launch sensor_hub sensor_hub.launch.py "$@"
