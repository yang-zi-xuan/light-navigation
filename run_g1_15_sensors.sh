#!/usr/bin/env bash
set -eo pipefail
G1_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$G1_WS/cpu_scheduler/enroll.sh"
astra_cpu_enroll phone
source "$G1_WS/hiking_deploy_g1/setup_g1_foxy.sh"
G1_CAMERA_OWNER="g1-15-sensors-$$"
python "$G1_WS/g1_sensor_recorder/camera_control.py" acquire --owner "$G1_CAMERA_OWNER" --pid "$$" --config "$G1_WS/hiking_deploy_g1/instinct_onboard/configs/g1_four_policies.yaml"
# Both exec calls retain the camera owner PID and the standard collection lock.
# The shared camera manager reclaims dead owners without disturbing other users.
export SENSOR_HUB_SKIP_UNITREE_SETUP=1
exec bash "$G1_WS/zixuan.yang-dev/sensor_hub/scripts/start_sensor_hub.sh" \
    config:="${G1_SENSOR_CONFIG:-$G1_WS/zixuan.yang-dev/sensor_hub/config/sensors_g1_15.yaml}" "$@"
