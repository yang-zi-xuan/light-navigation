#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$workspace/hiking_deploy_g1/setup_g1_foxy.sh"
export PYTHONPATH="$workspace/astra_tools:$workspace/zixuan.yang-dev/sensor_hub:${PYTHONPATH:-}"
for argument in "$@"; do
  case "$argument" in
    -h|--help) exec python "$workspace/operations/g1_sensor_recorder/rgbd_capture.py" "$@" ;;
  esac
done
# Waiting starters remain shells, so cleanup only sees active RGB-D frontends.
# Python releases this transition lock after replacement and camera acquisition.
mkdir -p "$workspace/.runtime"
exec 9>"$workspace/.runtime/rgbd-start.lock"
if ! flock -w 170 9; then
  echo "RGB-D 采集正在切换，本次未启动。" >&2
  exit 73
fi
export ASTRA_RGBD_START_LOCK_FD=9
exec python "$workspace/operations/g1_sensor_recorder/rgbd_capture.py" "$@"
