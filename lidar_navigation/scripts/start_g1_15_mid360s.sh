#!/usr/bin/env bash
# G1 15 Mid360s acquisition only. No robot motion API or motor publisher.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
serial="$(tr -d '\000' < /proc/device-tree/serial-number)"
[[ "$serial" == 1421426022480 ]] || { echo 'G1 15 board identity mismatch' >&2; exit 1; }
source "$ROOT/../cpu_scheduler/enroll.sh"
astra_cpu_enroll critical-sensors
exec 9>/tmp/g1-15-mid360s.lock
flock -n 9 || { echo 'G1 15 Mid360s driver already running' >&2; exit 1; }
set +u
source /opt/ros/foxy/setup.bash
source "$HOME/cyclonedds_ws/install/setup.bash"
source "$ROOT/dependencies/livox_ws/install/local_setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="$ROOT/config/g1_15_cyclonedds.xml"
export LD_LIBRARY_PATH="$ROOT/dependencies/livox_sdk_install/lib:${LD_LIBRARY_PATH:-}"
exec ros2 run livox_ros_driver2 livox_ros_driver2_node --ros-args \
 -p xfer_format:=0 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0 \
 -p output_data_type:=0 -p frame_id:=livox_frame \
 -p user_config_path:="$ROOT/config/g1_15_mid360s.json" \
 -r /livox/lidar:=/utlidar/cloud_livox_mid360 \
 -r /livox/imu:=/utlidar/imu_livox_mid360
