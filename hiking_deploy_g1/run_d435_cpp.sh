#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="$ROOT/instinct_onboard/configs/g1_four_policies.yaml"
CONTROL_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --config) CONFIG="$2"; shift 2 ;;
    *) CONTROL_ARGS+=("$1"); shift ;;
  esac
done
source "$ROOT/../operations/cpu_scheduler/enroll.sh"
astra_cpu_enroll control
source "$ROOT/setup_g1_foxy.sh"
export HIKING_DEPLOY_ROOT="$ROOT"
test -x "$ROOT/instinct_onboard/cpp/build/g1_four_policies" || {
  echo "Build first: cmake -S '$ROOT/instinct_onboard/cpp' -B '$ROOT/instinct_onboard/cpp/build' && cmake --build '$ROOT/instinct_onboard/cpp/build' -j2"
  exit 1
}
CAMERA_CONTROL="$ROOT/../operations/g1_sensor_recorder/camera_control.py"
CAMERA_OWNER="hiking:$$"
CONTROL_PID=""
cleanup() {
  local result=$?
  trap - EXIT
  if [[ -n "$CONTROL_PID" ]]; then kill -INT "$CONTROL_PID" 2>/dev/null || true; wait "$CONTROL_PID" 2>/dev/null || true; fi
  if ! python "$CAMERA_CONTROL" release --owner "$CAMERA_OWNER" >/dev/null; then
    echo "共享相机清理未完成，请查看 $ROOT/.d435_validation/shared_camera.log" >&2
    if [[ "$result" -eq 0 ]]; then result=1; fi
  fi
  return "$result"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
python "$CAMERA_CONTROL" acquire --owner "$CAMERA_OWNER" --pid "$$" --config "$CONFIG"
"$ROOT/instinct_onboard/cpp/build/g1_four_policies" --root "$ROOT" --config "$CONFIG" "${CONTROL_ARGS[@]}" &
CONTROL_PID=$!
wait "$CONTROL_PID"
CONTROL_PID=""
