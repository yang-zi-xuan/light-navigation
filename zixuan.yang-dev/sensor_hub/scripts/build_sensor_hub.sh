#!/usr/bin/env bash
# Build this checkout only; never launch devices or reuse another sensor overlay.
set -eo pipefail
ROOT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
export SENSOR_HUB_REPO_ROOT="$ROOT_DIR"
if [[ "${SENSOR_HUB_SKIP_UNITREE_SETUP:-0}" != "1" ]]; then
    UNITREE_SETUP="${UNITREE_ROS2_SETUP:-/home/unitree/unitree_ros2/setup_default.sh}"
    if [[ ! -f "$UNITREE_SETUP" ]]; then
        echo "找不到 ROS 环境：$UNITREE_SETUP" >&2
        exit 1
    fi
    # shellcheck disable=SC1090
    source "$UNITREE_SETUP"
fi
cd "$ROOT_DIR"
exec colcon build --base-paths sensor_hub_msgs sensor_hub \
    --packages-select sensor_hub_msgs sensor_hub --symlink-install "$@"
