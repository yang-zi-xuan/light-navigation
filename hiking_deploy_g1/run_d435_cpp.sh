#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
if [[ "${1:-}" != --astra-controller-owner ]]; then
  exec bash "$ROOT/run_d435_cpp.sh" --astra-controller-owner "$@"
fi
shift
CONFIG="${ASTRA_LOCO_CONFIG:-$ROOT/instinct_onboard/configs/g1_four_policies.yaml}"
CONTROL_ARGS=()
CONTROL_MODE=dry-run
while [[ $# -gt 0 ]]; do
  case "$1" in
    --config) CONFIG="$2"; shift 2 ;;
    --nodryrun) CONTROL_MODE=actuated; CONTROL_ARGS+=("$1"); shift ;;
    *) CONTROL_ARGS+=("$1"); shift ;;
  esac
done
if [[ ! -f "$CONFIG" || ! -r "$CONFIG" ]]; then
  printf '底层运控配置不可读取：%s\n' "$CONFIG" >&2
  exit 2
fi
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
LIFECYCLE="$ROOT/d435_controller_owner.py"
STATE_DIR="$ROOT/../.runtime/d435-controller"
mkdir -p -- "$STATE_DIR"
exec {START_FD}>"$STATE_DIR/$CONTROL_MODE.start.lock"
flock -w 50 "$START_FD" || { echo "另一个底层运控启动仍在进行。" >&2; exit 73; }
exec {RUN_FD}>"$STATE_DIR/$CONTROL_MODE.runtime.lock"
ACQUIRE_PID=""
CONTROL_PID=""
CAMERA_ACQUISITION_STARTED=false
cleanup() {
  local result=$?
  trap - EXIT
  local child
  for child in "$ACQUIRE_PID" "$CONTROL_PID"; do
    [[ -n "$child" ]] || continue
    if ! /usr/bin/python3 "$LIFECYCLE" stop-child "$$" "$child"; then
      [[ "$result" != 0 ]] || result=73
      return "$result"
    fi
    wait "$child" 2>/dev/null || true
  done
  if [[ "$CAMERA_ACQUISITION_STARTED" == true ]] && ! python "$CAMERA_CONTROL" release --owner "$CAMERA_OWNER" {RUN_FD}>&- >/dev/null; then
    echo "共享相机清理未完成，请查看 $ROOT/.d435_validation/shared_camera.log" >&2
    if [[ "$result" -eq 0 ]]; then result=1; fi
  fi
  return "$result"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
/usr/bin/python3 "$LIFECYCLE" claim "$ROOT" "$$" "$RUN_FD" "$STATE_DIR/$CONTROL_MODE.owner.json" "$CONTROL_MODE"
exec {START_FD}>&-
CAMERA_ACQUISITION_STARTED=true
python "$CAMERA_CONTROL" acquire --owner "$CAMERA_OWNER" --pid "$$" --config "$CONFIG" {RUN_FD}>&- &
ACQUIRE_PID=$!
wait "$ACQUIRE_PID"
ACQUIRE_PID=""
"$ROOT/instinct_onboard/cpp/build/g1_four_policies" --root "$ROOT" --config "$CONFIG" "${CONTROL_ARGS[@]}" &
CONTROL_PID=$!
wait "$CONTROL_PID"
CONTROL_PID=""
