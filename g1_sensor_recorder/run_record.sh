#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DEPLOY_ROOT="$(cd -- "$ROOT/../hiking_deploy_g1" && pwd)"
source /opt/ros/foxy/setup.bash
source /home/unitree/cyclonedds_ws/install/setup.bash
export HIKING_DEPLOY_ROOT="$DEPLOY_ROOT"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=/home/unitree/cyclonedds_ws/cyclonedds.xml
PYTHON="${RECORDER_PYTHON:-$DEPLOY_ROOT/.venv/bin/python}"
exec "$PYTHON" -u "$ROOT/record.py" "$@"
