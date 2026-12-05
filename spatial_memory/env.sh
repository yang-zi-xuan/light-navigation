#!/usr/bin/env bash
# Source this file. Resolve the checkout from its own path, never another user's HOME.
SPATIAL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ASTRA_ROOT="$(cd -- "$SPATIAL_ROOT/.." && pwd)"
set +u
source /opt/ros/foxy/setup.bash
source "${G1_DDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
source "${G1_ROBOT_INTERFACES_SETUP:-$ASTRA_ROOT/robot_interfaces_ws/install/setup.bash}"
source "$SPATIAL_ROOT/install/local_setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${G1_DDS_CONFIG:-$ASTRA_ROOT/lightnav_navigation/config/g1_15_cyclonedds.xml}"
export ROS_DOMAIN_ID="${G1_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
if [[ -r /proc/device-tree/serial-number ]] &&
   [[ "$(tr -d '\0' </proc/device-tree/serial-number)" == 1421426022480 ]]; then
  source "$SPATIAL_ROOT/config/hands.sh"
fi
