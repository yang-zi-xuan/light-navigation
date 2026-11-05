#!/usr/bin/env bash
set -eo pipefail
G1_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$G1_WS/hiking_deploy_g1/setup_g1_foxy.sh"
source "$G1_WS/zixuan.yang-dev/install/local_setup.bash"
G1_CAMERA_OWNER="g1-15-sensors-$$"
python "$G1_WS/g1_sensor_recorder/camera_control.py" acquire --owner "$G1_CAMERA_OWNER" --pid "$$" --config "$G1_WS/hiking_deploy_g1/instinct_onboard/configs/g1_four_policies.yaml"
# Keep the camera owner PID equal to the foreground ROS launch process. The
# existing camera manager reclaims dead owners without disturbing other users.
exec ros2 launch sensor_hub sensor_hub.launch.py config:="$G1_WS/zixuan.yang-dev/sensor_hub/config/sensors_g1_15.yaml"
