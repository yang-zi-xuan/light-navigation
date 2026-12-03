#!/usr/bin/env bash
# Source this file. Resolve the checkout from its own path, never another user's HOME.
SPATIAL_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ASTRA_ROOT="$(cd -- "$SPATIAL_ROOT/.." && pwd)"
set +u
source /opt/ros/foxy/setup.bash
source "${G1_DDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
source "$ASTRA_ROOT/lidar_navigation/install/setup.bash"
source "$ASTRA_ROOT/robot_interfaces_ws/install/setup.bash"
source "$SPATIAL_ROOT/install/local_setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${G1_DDS_CONFIG:-$ASTRA_ROOT/lidar_navigation/config/g1_15_cyclonedds.xml}"
export ROS_DOMAIN_ID="${G1_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
# Fallback only. MCP and status prefer the nonce-verified user endpoint file.
export G1_SPATIAL_TASK_URL="${G1_SPATIAL_TASK_URL:-http://127.0.0.1:9228}"
source "$SPATIAL_ROOT/config/hands.sh"
