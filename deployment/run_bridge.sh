#!/usr/bin/env bash
# Environment and local endpoint ownership for the ROS Foxy bridge.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
tools="$root/astra_tools"
ros_python="${HIKING_ROS_PYTHON:-$root/hiking_deploy_g1/.venv/bin/python}"
sensor_setup="${G1_SENSOR_HUB_SETUP:-$root/zixuan.yang-dev/install/local_setup.bash}"
nav_setup="${G1_NAV_ROS_SETUP:-$root/lightnav_navigation/install/local_setup.bash}"

for required in "$sensor_setup" "$nav_setup"; do
    if [[ ! -f "$required" ]]; then
        echo "Astra ROS overlay missing: $required; run astra build." >&2
        exit 1
    fi
done
if [[ ! -x "$ros_python" ]]; then
    echo "Astra Foxy Python missing: $ros_python" >&2
    exit 1
fi

export HIKING_ROS_PYTHON="$ros_python"
set +u
source "$root/hiking_deploy_g1/setup_g1_foxy.sh" >&2
source "$sensor_setup" >&2
source "$nav_setup" >&2
set -u
source "$root/operations/cpu_scheduler/enroll.sh"
astra_cpu_enroll navigation

export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export OMP_WAIT_POLICY="${OMP_WAIT_POLICY:-PASSIVE}"
multiview_python="$root/.runtime/lightnav-multiview-python"
if [[ -d "$multiview_python" ]]; then
    tools="$tools:$multiview_python"
fi
export PYTHONPATH="$tools${PYTHONPATH:+:$PYTHONPATH}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/astra-ros-logs-${UID}}"
mkdir -p -- "$ROS_LOG_DIR"
gomp="${VLN_LIBGOMP:-/lib/aarch64-linux-gnu/libgomp.so.1}"
preload="${LD_PRELOAD:-}"
if [[ -f "$gomp" && ":$preload:" != *":$gomp:"* ]]; then
    preload="$gomp${preload:+:$preload}"
fi

# All launchers for this endpoint contend for this same per-user lock.
endpoint_hash="$(printf '%s' "$VLN_SENSOR_BRIDGE_ENDPOINT" | sha256sum)"
endpoint_hash="${endpoint_hash%% *}"
lock_dir="/tmp/astra-navigation-${UID}"
mkdir -p -m 700 -- "$lock_dir"
exec 9>"$lock_dir/bridge-$endpoint_hash.lock"
if ! flock -n 9; then
    echo "An Astra tool bridge already owns $VLN_SENSOR_BRIDGE_ENDPOINT." >&2
    exit 73
fi
exec env -u OPENAI_API_KEY LD_PRELOAD="$preload" \
    "$ros_python" -m agent_harness.ros_sensor_bridge
