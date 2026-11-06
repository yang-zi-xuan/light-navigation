#!/usr/bin/env bash
# Collect only phone images/GPS/navigation; no lidar or motor startup.
set -eo pipefail
ASTRA_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$ASTRA_ROOT/cpu_scheduler/enroll.sh"
astra_cpu_enroll phone
source "$ASTRA_ROOT/hiking_deploy_g1/setup_g1_foxy.sh"
export SENSOR_HUB_SKIP_UNITREE_SETUP=1
export SENSOR_HUB_REPLACE_EXISTING=1
exec bash "$ASTRA_ROOT/zixuan.yang-dev/sensor_hub/scripts/start_sensor_hub.sh" \
  config:="$ASTRA_ROOT/zixuan.yang-dev/sensor_hub/config/sensors_phone.yaml" "$@"
