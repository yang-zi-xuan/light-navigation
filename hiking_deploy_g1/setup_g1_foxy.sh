HIKING_SETUP_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export HIKING_ROS_PYTHON="${HIKING_ROS_PYTHON:-$HIKING_SETUP_DIR/.venv/bin/python}"
HIKING_SETUP_DDS="${G1_DDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
HIKING_SETUP_INTERFACES="${G1_ROBOT_INTERFACES_SETUP:-$HIKING_SETUP_DIR/../robot_interfaces_ws/install/local_setup.bash}"
HIKING_SETUP_ACTIVATE="${HIKING_ROS_ENV:-$(dirname -- "$HIKING_ROS_PYTHON")/activate}"

if [[ ! -x "$HIKING_ROS_PYTHON" ]]; then
    echo "ROS Foxy Python not found: $HIKING_ROS_PYTHON" >&2
    return 1
fi
source /opt/ros/foxy/setup.bash || return 1
source "$HIKING_SETUP_DDS" || return 1
if [[ -n "${HIKING_ROS_ENV:-}" || -f "$HIKING_SETUP_ACTIVATE" ]]; then
    source "$HIKING_SETUP_ACTIVATE" || return 1
fi

export HIKING_DEPLOY_ROOT="$HIKING_SETUP_DIR"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${G1_DDS_CONFIG:-$HIKING_SETUP_DIR/../lightnav_navigation/config/g1_15_cyclonedds.xml}"

# ROS entry points may use the system interpreter. Expose the chosen venv's
# packages as well, including when its prefix contains spaces.
HIKING_SETUP_SITE="$("$HIKING_ROS_PYTHON" -c 'import os, sysconfig; print(os.pathsep.join(dict.fromkeys(sysconfig.get_path(k) for k in ("purelib", "platlib"))))')" || return 1
export PYTHONPATH="$HIKING_SETUP_SITE:$HIKING_SETUP_DIR/instinct_onboard/scripts${PYTHONPATH:+:$PYTHONPATH}"
if [[ -f /lib/aarch64-linux-gnu/libgomp.so.1 ]]; then
    export LD_PRELOAD="/lib/aarch64-linux-gnu/libgomp.so.1${LD_PRELOAD:+:$LD_PRELOAD}"
fi

source "$HIKING_SETUP_INTERFACES"
