#!/usr/bin/env bash
# Standalone localization, map, planner, tracker and web console for SONIC.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
pockets=()
usage="用法：bash $0 [--pocket3] [--pocket4]"
for option in "$@"; do
  case "$option" in
    --pocket3|--pocket4)
      for existing in "${pockets[@]}"; do
        [[ "$existing" != "${option#--}" ]] || { echo "$usage" >&2; exit 2; }
      done
      pockets+=("${option#--}") ;;
    -h|--help) echo "$usage"; exit 0 ;;
    *) echo "$usage" >&2; exit 2 ;;
  esac
done

domain=${G1_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}
if ! [[ "$domain" =~ ^[0-9]{1,3}$ ]] || (( 10#$domain > 232 )); then
  echo "ROS domain must be an integer from 0 to 232: $domain" >&2; exit 2
fi
[[ -f "$ROOT/install/setup.bash" ]] || { echo "请先构建雷达工作区 $ROOT" >&2; exit 1; }
set +u
source /opt/ros/foxy/setup.bash
source "${G1_DDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
source "$ROOT/install/setup.bash"
set -u
export ROS_DOMAIN_ID=$((10#$domain)) RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${G1_DDS_CONFIG:-$ROOT/config/g1_15_cyclonedds.xml}"
export G1_CONTROLLER=sonic G1_QUEUE_STORE="" G1_WORKSPACE_ROOT="$(dirname -- "$ROOT")"
export G1_CONSOLE_LAUNCHER="$ROOT/scripts/run_jiarun_console.sh"
export G1_CONSOLE_WORKSPACE="${G1_CONSOLE_WORKSPACE:-$HOME/jiarun/G1_of_Astra_ws}" G1_CONSOLE_ENABLE_GOALS=true
unset G1_SONIC_SPLIT_MOTION
/usr/bin/python3 "$ROOT/scripts/check_navigation_install.py" --actuate false --controller sonic --radar-only
source "$ROOT/scripts/fusion_pockets.sh"
prepare_fusion_pockets
source "$ROOT/../cpu_scheduler/enroll.sh"
astra_cpu_enroll radar

# Coordinate with the existing radar launchers. The SONIC terminal owns bridge.lock.
locks="$HOME/.cache/g1-debug-locks"
mkdir -p "$locks"
exec 7>"$locks/takeover.lock" 8>"$locks/control.lock" 9>"/tmp/longan-lidar-fusion-${UID}.lock"
exec 14>"$locks/localization.lock" 15>"$locks/navigation.lock" 16>"$locks/web.lock"
for fd in 7 8 9 14 15 16; do
  flock -n "$fd" || { echo '已有雷达导航或网页终端在运行，请先退出原雷达实例。' >&2; exit 73; }
done
/usr/bin/python3 "$ROOT/scripts/radar_process_guard.py" --check-split-radar
bash "$G1_CONSOLE_LAUNCHER" --check-only
lock_fusion_pockets
export G1_SONIC_SPLIT_RADAR=1
# G1 #15's installed driver and tool bridge are shared with the observer.
# The spatial services subscribe to the single LIO started by fusion.launch.py.
if [[ -r /proc/device-tree/serial-number ]] &&
   [[ "$(tr -d '\0' </proc/device-tree/serial-number)" == 1421426022480 ]]; then
  /usr/bin/python3 "$ROOT/../spatial_memory/scripts/services.py" ensure-radar
fi
launch=(/usr/bin/python3 "$ROOT/scripts/g1_process_lifecycle.py" --startup-lock-fd 7 --run-owned "$ROOT" --
        ros2 launch g1_navigation_bringup fusion.launch.py actuate:=false console:=true "${pocket_arguments[@]}")
echo '启动独立雷达导航。此终端提供定位、地图和导航，Ctrl+C 退出雷达。'
if (( ${#pockets[@]} )); then
  exec /usr/bin/python3 -c 'import os, sys; os.set_inheritable(19, False); os.execv(sys.argv[1], sys.argv[1:])' "${launch[@]}"
fi
exec "${launch[@]}"
