#!/usr/bin/env bash
# Collect phone images/GPS/navigation, optionally with a Pocket camera; no motor startup.
# Replace old same-domain collectors and their leftover phone capture processes before launch.
# Usage: bash run_phone_sensors.sh [--pocket4|--pocket3] [ROS launch arguments...]
set -eo pipefail
ASTRA_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PHONE_SENSOR_CONFIG="$ASTRA_ROOT/zixuan.yang-dev/sensor_hub/config/sensors_phone.yaml"
case "${1:-}" in
  --pocket4)
    PHONE_SENSOR_CONFIG="$ASTRA_ROOT/zixuan.yang-dev/sensor_hub/config/sensors_phone_pocket4.yaml"
    shift ;;
  --pocket3)
    PHONE_SENSOR_CONFIG="$ASTRA_ROOT/zixuan.yang-dev/sensor_hub/config/sensors_codex.yaml"
    shift ;;
esac
source "$ASTRA_ROOT/operations/cpu_scheduler/enroll.sh"
astra_cpu_enroll phone
export ASTRA_CPU_SCHEDULER="$ASTRA_ROOT/operations/cpu_scheduler/scheduler.py"
source "$ASTRA_ROOT/hiking_deploy_g1/setup_g1_foxy.sh"
export SENSOR_HUB_SKIP_UNITREE_SETUP=1
export SENSOR_HUB_REPLACE_EXISTING="${SENSOR_HUB_REPLACE_EXISTING:-1}"
exec bash "$ASTRA_ROOT/zixuan.yang-dev/sensor_hub/scripts/start_sensor_hub.sh" \
  config:="$PHONE_SENSOR_CONFIG" "$@"
