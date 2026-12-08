#!/usr/bin/env bash
# Own the LightNav executor, custom motion bridge and optional camera processes.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
action="${1:-start}"
[[ $# == 0 ]] || shift
actuate=false
pockets=()
shared_locks="$HOME/.cache/g1-debug-locks"
lifecycle=/usr/bin/python3
lifecycle_script="$ROOT/scripts/g1_process_lifecycle.py"

usage() {
  echo "用法：$0 {build|start|restart|shutdown|lifecycle-status|pause|stop|resume|status}"
  echo "start/restart 选项：[--actuate|--no-actuate] [--controller custom] [--pocket3] [--pocket4]"
}

lock_takeover() {
  mkdir -p "$shared_locks"
  # The supervisor releases this lock after registering its launch.
  exec 7>"$shared_locks/takeover.lock"
  flock -n 7 || { echo "另一导航入口正在启动。" >&2; exit 73; }
}

check_motion_conflicts() {
  local owned_pids="$1" conflicts line
  local -a foreign=()
  conflicts="$("$lifecycle" "$ROOT/scripts/motion_process_guard.py")"
  while IFS= read -r line; do
    [[ -n "$line" ]] || continue
    [[ " $owned_pids " == *" ${line%% *} "* ]] || foreign+=("$line")
  done <<< "$conflicts"
  if (( ${#foreign[@]} )); then
    echo "已有导航执行器或运动桥，请先在所属入口退出。" >&2
    printf '%s\n' "${foreign[@]}" >&2
    exit 73
  fi
}

lock_motion_outputs() {
  exec 8>"$shared_locks/control.lock"
  exec 17>"$shared_locks/bridge.lock"
  flock -n 8 && flock -n 17 || { echo "运动桥运行锁仍被占用。" >&2; exit 73; }
}

lock_navigation() {
  exec 15>"$shared_locks/navigation.lock"
  flock -n 15 || { echo "导航运行锁仍被占用。" >&2; exit 73; }
}

case "$action" in
  -h|--help) usage; exit 0 ;;
  build)
    [[ $# == 0 ]] || { usage >&2; exit 2; }
    exec bash "$ROOT/scripts/build_g1_workspace.sh"
    ;;
  lifecycle-status|shutdown)
    [[ $# == 0 ]] || { usage >&2; exit 2; }
    operation=status
    [[ "$action" != shutdown ]] || operation=shutdown
    exec "$lifecycle" "$lifecycle_script" "--${operation}-owned" "$ROOT"
    ;;
  start|restart)
    mode_given=false
    while (( $# > 0 )); do
      case "$1" in
        --actuate|--no-actuate)
          [[ "$mode_given" == false ]] || { usage >&2; exit 2; }
          mode_given=true
          [[ "$1" != --actuate ]] || actuate=true
          shift ;;
        --controller)
          [[ "${2:-}" == custom ]] || { usage >&2; exit 2; }
          shift 2 ;;
        --pocket3|--pocket4)
          for camera in "${pockets[@]}"; do
            [[ "$camera" != "${1#--}" ]] || { usage >&2; exit 2; }
          done
          pockets+=("${1#--}"); shift ;;
        *) usage >&2; exit 2 ;;
      esac
    done
    ;;
  pause|stop|resume|status)
    [[ $# == 0 ]] || { usage >&2; exit 2; }
    ;;
  *) usage >&2; exit 2 ;;
esac

ros_domain=${G1_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}
if ! [[ "$ros_domain" =~ ^[0-9]{1,3}$ ]] || (( 10#$ros_domain > 232 )); then
  echo "ROS domain must be an integer from 0 to 232: $ros_domain" >&2; exit 2
fi
if [[ "$action" =~ ^(start|restart)$ && "$actuate" == false && "${#pockets[@]}" -eq 0 ]]; then
  if [[ "$action" == restart ]]; then
    lock_takeover
    "$lifecycle" "$lifecycle_script" --shutdown-owned "$ROOT"
  fi
  echo "观察模式由相机采集和模型工具桥提供。"
  exit 0
fi
[[ -f "$ROOT/install/setup.bash" ]] || {
  echo "请先构建本工作区：bash $ROOT/scripts/fusion_control.sh build" >&2; exit 1
}
set +u
source /opt/ros/foxy/setup.bash
source "${G1_DDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
source "$ROOT/install/setup.bash"
set -u
export ROS_DOMAIN_ID=$((10#$ros_domain)) RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${G1_DDS_CONFIG:-$ROOT/config/g1_15_cyclonedds.xml}"

case "$action" in
  pause|stop)
    exec timeout 5 ros2 service call /g1/control/pause std_srvs/srv/Trigger '{}'
    ;;
  resume)
    exec timeout 5 ros2 service call /g1/navigation/bridge_resume std_srvs/srv/Trigger '{}'
    ;;
  status)
    exec ros2 topic echo /g1/controller/status
    ;;
esac

command -v ros2 >/dev/null || { echo "ROS 2 启动命令不可用。" >&2; exit 1; }
/usr/bin/python3 "$ROOT/scripts/check_navigation_install.py" --actuate "$actuate"
source "$ROOT/scripts/fusion_pockets.sh"
prepare_fusion_pockets
source "$ROOT/../operations/cpu_scheduler/enroll.sh"
export G1_FUSION_CPU_SCHEDULER="$ROOT/../operations/cpu_scheduler/scheduler.py"
role=phone
[[ "$actuate" != true ]] || role=control
astra_cpu_enroll "$role"

lock_takeover

owner_state="$ROOT/runtime/process_owner.json"
owner_alive=false
owner_actuates=false
active_actuating_launch=false
owned_pids=
if [[ -e "$owner_state" ]]; then
  owned_status="$("$lifecycle" "$lifecycle_script" --status-owned "$ROOT")"
  owner_info="$("$lifecycle" -c '
import json, sys
state = json.loads(sys.argv[1])
alive = state["owner_alive"]
actuates = bool(state.get("companion_token"))
pids = state.get("owned_pids", ())
print(json.dumps(alive), json.dumps(alive and actuates),
      json.dumps(actuates and (alive or bool(pids))), *("PID={}".format(pid) for pid in pids))
' "$owned_status")"
  read -r owner_alive owner_actuates active_actuating_launch owned_pids <<< "$owner_info"
fi
if [[ "$action" == start && "$actuate" == false && "$active_actuating_launch" == true ]]; then
  echo "本工作区仍有行走启动进程，Pocket 采集未启动。" >&2
  exit 73
fi
lock_fusion_pockets

companion=()
if [[ "$actuate" == true ]]; then
  export ASTRA_LOCO_CONFIG="${ASTRA_LOCO_CONFIG:-$ROOT/../hiking_deploy_g1/instinct_onboard/configs/g1_four_policies.yaml}"
  check_motion_conflicts "$owned_pids"
  exec 18>"$shared_locks/sonic-motion.lock"
  flock -sn 18 || { echo "另一个运控实例仍在运行。" >&2; exit 73; }
  if [[ "$owner_actuates" == false ]]; then
    lock_motion_outputs
  fi
  companion=(--companion "ros2 launch navigation_bridge navigation_bridge.launch.py fusion_mode:=true")
fi
if [[ "$owner_alive" == false ]]; then
  lock_navigation
fi

# Run the same handoff for start and restart. Defer only locks held by the old owner.
if [[ -e "$owner_state" ]]; then
  "$lifecycle" "$lifecycle_script" --shutdown-owned "$ROOT"
  if [[ "$actuate" == true ]]; then
    check_motion_conflicts ""
  fi
fi
if [[ "$actuate" == true && "$owner_actuates" == true ]]; then
  lock_motion_outputs
fi
if [[ "$owner_alive" == true ]]; then
  lock_navigation
fi

export G1_CONTROLLER=custom
launch=("$lifecycle" "$lifecycle_script" --startup-lock-fd 7 "${companion[@]}" --run-owned "$ROOT"
        -- ros2 launch g1_navigation_bringup fusion.launch.py "actuate:=$actuate"
        "odometry_source:=${ASTRA_ODOMETRY_SOURCE:-lidar}"
        "${pocket_arguments[@]}")
if (( ${#pockets[@]} )); then
  exec /usr/bin/python3 -c 'import os, sys; os.set_inheritable(19, False); os.execv(sys.argv[1], sys.argv[1:])' "${launch[@]}"
fi
exec "${launch[@]}"
