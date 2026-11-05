ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/foxy/setup.bash
source /home/unitree/cyclonedds_ws/install/setup.bash
source "$ROOT/.venv/bin/activate"

export HIKING_DEPLOY_ROOT="$ROOT"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${G1_DDS_CONFIG:-$ROOT/../lidar_navigation/config/g1_15_cyclonedds.xml}"
export PYTHONPATH="$ROOT/instinct_onboard/scripts:${PYTHONPATH:-}"

# G1 15 runtime libraries for ROS Python entry points and ARM64 OpenMP.
export LD_PRELOAD="/lib/aarch64-linux-gnu/libgomp.so.1${LD_PRELOAD:+:$LD_PRELOAD}"
export PYTHONPATH="$ROOT/.venv/lib/python3.8/site-packages:${PYTHONPATH:-}"

source /home/unitree/longan-codex-dev/robot_interfaces_ws/install/local_setup.bash
