#!/usr/bin/env bash
# Build only the spatial package. Existing navigation and motion installs stay intact.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ASTRA="$(dirname -- "$ROOT")"
set +u
source /opt/ros/foxy/setup.bash
source "${G1_DDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
source "$ASTRA/lidar_navigation/install/setup.bash"
source "$ASTRA/robot_interfaces_ws/install/setup.bash"
set -u
cd "$ROOT"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
exec nice -n 15 colcon build --base-paths src --packages-select g1_spatial_memory \
  --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
