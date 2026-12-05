#!/usr/bin/env bash
# Own Point-LIO and, when explicitly requested, the LightNav tracker and custom motion bridge.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
action="${1:-start}"
[[ $# == 0 ]] || shift
actuate=false
reuse_owned_lio=false
localization_arguments=()
pockets=()
shared_locks="$HOME/.cache/g1-debug-locks"
lifecycle=/usr/bin/python3
lifecycle_script="$ROOT/scripts/g1_process_lifecycle.py"
usage() {
  echo "用法：$0 {build|start|restart|shutdown|lifecycle-status|pause|stop|resume|status}"
  echo "start/restart 选项：[--actuate|--no-actuate] [--controller custom] [--pocket3] [--pocket4]"
  echo "G1_LIO_CONFIG 可指定本机 Point-LIO 参数文件。"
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
        --reuse-owned-lio) reuse_owned_lio=true; shift ;;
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
    if [[ "$reuse_owned_lio" == true ]]; then
      [[ "$actuate" == false ]] || { echo "--reuse-owned-lio 仅用于观察入口。" >&2; exit 2; }
      localization_arguments=(localization:=false)
    fi
    if [[ -n "${G1_LIO_CONFIG:-}" ]]; then
      [[ -f "$G1_LIO_CONFIG" && -r "$G1_LIO_CONFIG" ]] || {
        echo "无法读取 Point-LIO 参数文件：$G1_LIO_CONFIG" >&2; exit 2;
      }
      lio_config="$(realpath -- "$G1_LIO_CONFIG")"
      localization_arguments+=("lio_config:=$lio_config")
    fi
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
[[ -f "$ROOT/install/setup.bash" ]] || {
  echo "请先构建本工作区：bash $ROOT/scripts/fusion_control.sh build" >&2; exit 1;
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
    exec ros2 topic echo /point_lio_enhance/lio_info
    ;;
esac

/usr/bin/python3 "$ROOT/scripts/check_navigation_install.py" --actuate "$actuate"
source "$ROOT/scripts/fusion_pockets.sh"
prepare_fusion_pockets
source "$ROOT/../cpu_scheduler/enroll.sh"
astra_cpu_enroll radar

mkdir -p "$shared_locks"
exec 18>"$shared_locks/sonic-motion.lock"
flock -sn 18 || { echo "另一个运控实例仍在运行。" >&2; exit 73; }
# Serialize ownership transfer; the supervisor releases this lock after recording its PID.
exec 7>"$shared_locks/takeover.lock"
flock -n 7 || { echo "另一定位导航入口正在启动。" >&2; exit 73; }
lock_fusion_pockets
if [[ "$action" == restart ]]; then
  "$lifecycle" "$lifecycle_script" --shutdown-owned "$ROOT"
fi

if [[ "$reuse_owned_lio" == true ]]; then
  /usr/bin/python3 "$ROOT/../spatial_memory/scripts/services.py" check-observer
else
  conflicts="$(/usr/bin/python3 "$ROOT/scripts/radar_process_guard.py" --check-only)"
  if [[ -n "$conflicts" ]]; then
    echo "已有定位、导航或运动桥，请先在所属入口退出。" >&2
    printf '%s\n' "$conflicts" >&2
    exit 73
  fi
fi
exec 8>"$shared_locks/control.lock"
exec 14>"$shared_locks/localization.lock"
exec 15>"$shared_locks/navigation.lock"
if ! flock -n 8 || { [[ "$reuse_owned_lio" == false ]] && ! flock -n 14; } || ! flock -n 15; then
  echo "定位或导航运行锁仍被占用。" >&2; exit 73
fi
companion=()
if [[ "$actuate" == true ]]; then
  exec 17>"$shared_locks/bridge.lock"
  flock -n 17 || { echo "运动桥运行锁仍被占用。" >&2; exit 73; }
  companion=(--companion "ros2 launch navigation_bridge navigation_bridge.launch.py fusion_mode:=true")
fi
exec 9>"/tmp/longan-lidar-fusion-${UID}.lock"
flock -n 9 || { echo "定位导航运行锁仍被占用。" >&2; exit 73; }

export G1_CONTROLLER=custom G1_WORKSPACE_ROOT="$(dirname -- "$ROOT")"
if [[ -r /proc/device-tree/serial-number ]] &&
   [[ "$(tr -d '\0' </proc/device-tree/serial-number)" == 1421426022480 ]]; then
  /usr/bin/python3 "$ROOT/../spatial_memory/scripts/services.py" ensure
fi
launch=("$lifecycle" "$lifecycle_script" --startup-lock-fd 7 "${companion[@]}" --run-owned "$ROOT"
        -- ros2 launch g1_navigation_bringup fusion.launch.py "actuate:=$actuate"
        "${pocket_arguments[@]}" "${localization_arguments[@]}")
if (( ${#pockets[@]} )); then
  exec /usr/bin/python3 -c 'import os, sys; os.set_inheritable(19, False); os.execv(sys.argv[1], sys.argv[1:])' "${launch[@]}"
fi
exec "${launch[@]}"
