#!/usr/bin/env bash
# Collect phone images/GPS/navigation, optionally with Pocket 3; no D435, lidar or motor startup.
# Usage: bash run_phone_sensors.sh [--pocket3] [ROS launch arguments...]
set -eo pipefail
ASTRA_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PHONE_SENSOR_CONFIG="$ASTRA_ROOT/zixuan.yang-dev/sensor_hub/config/sensors_phone.yaml"
if [[ "${1:-}" == "--pocket3" ]]; then
  PHONE_SENSOR_CONFIG="$ASTRA_ROOT/zixuan.yang-dev/sensor_hub/config/sensors_codex.yaml"
  shift
fi
source "$ASTRA_ROOT/cpu_scheduler/enroll.sh"
astra_cpu_enroll phone
source "$ASTRA_ROOT/hiking_deploy_g1/setup_g1_foxy.sh"
export SENSOR_HUB_SKIP_UNITREE_SETUP=1
export SENSOR_HUB_REPLACE_EXISTING=1
exec bash "$ASTRA_ROOT/zixuan.yang-dev/sensor_hub/scripts/start_sensor_hub.sh" \
  config:="$PHONE_SENSOR_CONFIG" "$@"
