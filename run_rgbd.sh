#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$workspace/hiking_deploy_g1/setup_g1_foxy.sh"
export PYTHONPATH="$workspace/vln_demo:$workspace/zixuan.yang-dev/sensor_hub:${PYTHONPATH:-}"
exec python "$workspace/g1_sensor_recorder/rgbd_capture.py" "$@"
