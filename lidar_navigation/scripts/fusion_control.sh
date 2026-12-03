#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
action="${1:-start}"
actuate=true
reuse_owned_lio=false
localization_arguments=()
# Locomotion controller the actuator outlet drives, chosen by the operator for
# the whole run: the custom policy (default) or Unitree's official controller.
controller=custom
end_effector=
pockets=()
pocket_usage="[--pocket3] [--pocket4]"
unset G1_SONIC_SPLIT_MOTION
shared_locks="$HOME/.cache/g1-debug-locks"
# Old combined entries may stop a bridge or clear its controller selection.
# Keep them out while a separately started SONIC motion terminal owns it.
lock_combined_mode() {
  mkdir -p "$shared_locks"
  exec 18>"$shared_locks/sonic-motion.lock"
  flock -sn 18 || { echo "SONIC 运控单独运行中，请在其终端按 Ctrl+C 停止。" >&2; exit 73; }
}
if [[ "$action" == start || "$action" == restart ]]; then
  usage="用法：$0 $action [--actuate|--no-actuate] [--controller custom|official|sonic] [--no-dry-run] [--end-effector rubber_hand|dex3|inspire_dfq] $pocket_usage"
  mode_given=false
  no_dry_run=false
  shift
  while (( $# > 0 )); do
    case "$1" in
      --actuate|--no-actuate)
        [[ "$mode_given" == false ]] || { echo "$usage" >&2; exit 2; }
        mode_given=true
        [[ "$1" != --no-actuate ]] || actuate=false
        shift ;;
      --reuse-owned-lio)
        reuse_owned_lio=true; shift ;;
      --no-dry-run)
        no_dry_run=true
        shift ;;
      --controller)
        [[ "${2:-}" == custom || "${2:-}" == official || "${2:-}" == sonic ]] || { echo "$usage" >&2; exit 2; }
        controller="$2"; shift 2 ;;
      --end-effector)
        [[ "${2:-}" == rubber_hand || "${2:-}" == dex3 || "${2:-}" == inspire_dfq ]] || { echo "$usage" >&2; exit 2; }
        end_effector="$2"; shift 2 ;;
      --pocket3|--pocket4)
        for camera in "${pockets[@]}"; do
          [[ "$camera" != "${1#--}" ]] || { echo "$usage" >&2; exit 2; }
        done
        pockets+=("${1#--}"); shift ;;
      *) echo "$usage" >&2; exit 2 ;;
    esac
  done
  if [[ "$reuse_owned_lio" == true ]]; then
    [[ "$actuate" == false && "$controller" == custom ]] || { echo "--reuse-owned-lio requires the default read-only observer." >&2; exit 2; }
    localization_arguments=(localization:=false)
  fi
  if [[ "$actuate" == false && "$controller" == official ]]; then
    echo "观察模式不启动运控出口，不能选择运控。$usage" >&2; exit 2
  fi
  # Always require an explicit motor-output selection for the SONIC profile.
  if [[ "$controller" == sonic && "$mode_given" == false ]]; then actuate=false; fi
  if [[ "$no_dry_run" == true && ( "$controller" != sonic || "$actuate" != true ) ]]; then
    echo "--no-dry-run 仅适用于 --controller sonic --actuate。$usage" >&2; exit 2
  fi
  if [[ "$controller" == sonic && "$actuate" == true ]]; then
    if (( ${#pockets[@]} )); then
      echo "Pocket 采集请在独立雷达终端使用 bash $ROOT/scripts/sonic_radar.sh $pocket_usage" >&2; exit 2
    fi
    end_effector=${end_effector:-inspire_dfq}
  else
    end_effector=${end_effector:-rubber_hand}
  fi
  # Validate before restart stops a healthy instance. Canonical decimal domain
  # also gives the owner and every launch child the same /proc identity.
  ros_domain=${G1_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}
  if ! [[ "$ros_domain" =~ ^[0-9]{1,3}$ ]] || (( 10#$ros_domain > 232 )); then
    echo "ROS domain must be an integer from 0 to 232: $ros_domain" >&2; exit 2
  fi
  export ROS_DOMAIN_ID=$((10#$ros_domain))
fi
case "$action" in
  lifecycle-status)
    exec /usr/bin/python3 "$ROOT/scripts/g1_process_lifecycle.py" --status-owned "$ROOT"
    ;;
  shutdown)
    [[ $# == 1 ]] || { echo "用法：$0 shutdown" >&2; exit 2; }
    lock_combined_mode
    /usr/bin/python3 "$ROOT/scripts/g1_process_lifecycle.py" --shutdown-owned "$ROOT"
    status=$?
    # An explicit shutdown discards the persisted route; the next start begins empty.
    rm -f "$ROOT/runtime/goal_queue.json" "$ROOT/runtime/goal_queue.json.tmp"
    /usr/bin/python3 "$ROOT/scripts/controller_selection.py" clear --root "$ROOT"
    exit "$status"
    ;;
  arm-status)
    # Local socket only: works without the ROS environment.
    exec /usr/bin/python3 "$ROOT/scripts/g1_arm_ctl.py" status
    ;;
  arm-probe)
    [[ $# -le 2 && "${2:-12}" =~ ^[0-9]{1,3}$ ]] && \
      (( 10#${2:-12} >= 10 && 10#${2:-12} <= 100 )) || {
        echo "用法：$0 arm-probe [10..100]" >&2; exit 2; }
    ;;
  arm-release)
    # Give the arms back to the official controller, whatever a model session left behind.
    if [[ "${2:-}" != --direct ]]; then
      [[ $# == 1 ]] || { echo "用法：$0 arm-release [--direct]" >&2; exit 2; }
      exec /usr/bin/python3 "$ROOT/scripts/g1_arm_ctl.py" release
    fi
    [[ $# == 2 ]] || { echo "用法：$0 arm-release [--direct]" >&2; exit 2; }
    # --direct continues below: it needs the SDK libraries of the built workspace.
    ;;
  restart)
    action=start
    ;;
esac
if [[ "$action" == build ]]; then
  cd "$ROOT"
  exec bash scripts/build_g1_workspace.sh
fi
if [[ ! -f "$ROOT/install/setup.bash" ]]; then
  echo "请先构建本工作区：bash $ROOT/scripts/fusion_control.sh build" >&2
  exit 1
fi
set +u
source /opt/ros/foxy/setup.bash
source "${G1_DDS_SETUP:-$HOME/cyclonedds_ws/install/setup.bash}"
source "$ROOT/install/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="${G1_DDS_CONFIG:-$ROOT/config/g1_15_cyclonedds.xml}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-${G1_ROS_DOMAIN_ID:-0}}"
case "$action" in
  start)
    # Fail incomplete installations once, before an owner can enter its restart loop.
    /usr/bin/python3 "$ROOT/scripts/check_navigation_install.py" --actuate "$actuate" --controller "$controller"
    if [[ "$controller" == sonic ]]; then
      export G1_SONIC_BIN="${G1_SONIC_BIN:-$ROOT/../sonic_g1/build/sonic_planner}"
      export G1_SONIC_CONFIG="${G1_SONIC_CONFIG:-$ROOT/../sonic_g1/config}"
      export G1_SONIC_SOCKET="${G1_SONIC_SOCKET:-/tmp/g1_sonic_outlet.sock}"
      export G1_SONIC_BACKEND="${G1_SONIC_BACKEND:-onnx}"
      export G1_SONIC_ACTUATE="$actuate"
      export G1_SONIC_NO_DRY_RUN="$no_dry_run"
      if [[ ! -x "$G1_SONIC_BIN" || ! -r "$G1_SONIC_CONFIG/sonic.json" ]]; then
        echo "SONIC binary or configuration is unavailable: $G1_SONIC_BIN / $G1_SONIC_CONFIG" >&2
        exit 1
      fi
      if [[ "$actuate" == true ]]; then
        mkdir -p "$shared_locks"
        exec 18>"$shared_locks/sonic-motion.lock"
        flock -n 18 || { echo "已有运控或联合导航实例，请在原终端按 Ctrl+C 后再启动 SONIC。" >&2; exit 73; }
        exec 17>"$shared_locks/bridge.lock"
        flock -n 17 || { echo "已有运动桥在运行，请先退出原运控终端。" >&2; exit 73; }
        /usr/bin/python3 "$ROOT/scripts/controller_selection.py" check --root "$ROOT" --controller sonic
        source "$ROOT/../cpu_scheduler/enroll.sh"
        astra_cpu_enroll control
        export G1_CONTROLLER=sonic G1_END_EFFECTOR="$end_effector" G1_SONIC_SPLIT_MOTION=1
        export G1_WORKSPACE_ROOT="$(dirname -- "$ROOT")"
        exec /usr/bin/python3 "$ROOT/scripts/run_sonic_motion.py" "$ROOT" "$end_effector"
      fi
    fi
    source "$ROOT/scripts/fusion_pockets.sh"
    prepare_fusion_pockets
    # The official controller cannot walk while the custom one owns the motors.
    /usr/bin/python3 "$ROOT/scripts/controller_selection.py" check --root "$ROOT" --controller "$controller"
    export G1_CONSOLE_LAUNCHER="$ROOT/scripts/run_jiarun_console.sh"
    export G1_CONSOLE_WORKSPACE="${G1_CONSOLE_WORKSPACE:-$HOME/jiarun/G1_of_Astra_ws}"
    export G1_CONSOLE_ENABLE_GOALS="$actuate"
    # Validate files/configuration before touching an existing navigation stack.
    # Its console may still own the port; probe that only after shutdown.
    bash "$G1_CONSOLE_LAUNCHER" --check-config
    # Enroll the lifecycle owner before taking over a healthy old instance.
    # All launch children and later recovery attempts inherit this CPU group.
    source "$ROOT/../cpu_scheduler/enroll.sh"
    astra_cpu_enroll radar
    lock_combined_mode
    # A short-lived lock serializes detection, shutdown and installation of the
    # next owner. The lifecycle owner releases it only after publishing its PID.
    exec 7>"$shared_locks/takeover.lock"
    flock -n 7 || { echo "另一雷达启动正在接替旧实例，请稍后再试。" >&2; exit 73; }
    lock_fusion_pockets
    python3 - <<'PY'
from pathlib import Path
import os
conflicts = []
for process in Path('/proc').iterdir():
    if not process.name.isdigit() or int(process.name) == os.getpid():
        continue
    try:
        argv = [s.decode(errors='replace') for s in (process/'cmdline').read_bytes().split(b'\0') if s]
        if not argv:
            continue
        if 'agent_harness.ros_sensor_bridge' in argv:
            environment = (process/'environ').read_bytes().split(b'\0')
            if b'VLN_MOTION_BACKEND=lidar' not in environment:
                conflicts.append(process.name)
    except (OSError, ValueError):
        continue
if conflicts:
    raise SystemExit('直控 Astra 仍在运行，请先停止直控任务。PID: '+','.join(conflicts))
PY
    if [[ "$reuse_owned_lio" == true ]]; then
      /usr/bin/python3 "$ROOT/../spatial_memory/scripts/services.py" check-observer
    else
      python3 "$ROOT/scripts/radar_process_guard.py"
    fi
    exec 8>"$shared_locks/control.lock"
    if ! flock -n 8; then
      echo "仍有未能接替的 G1 托管入口占用锁，取消本次启动。" >&2
      exit 1
    fi
    # Legacy direct run_g1_debug entries hold these component locks even without
    # g1_control. Keep them for this entire owned lifetime, including recovery.
    exec 14>"$shared_locks/localization.lock"
    exec 15>"$shared_locks/navigation.lock"
    if { [[ "$reuse_owned_lio" == false ]] && ! flock -n 14; } || ! flock -n 15; then
      echo "已有定位或导航入口运行，请先退出原入口。" >&2
      exit 1
    fi
    # Keep the console reservation during whole-stack backoff as well.
    exec 16>"$shared_locks/web.lock"
    flock -n 16 || { echo "已有 console 入口运行，请先在所属工作区关闭。" >&2; exit 1; }
    bash "$G1_CONSOLE_LAUNCHER" --check-only
    if [[ "$actuate" == true || "$controller" == sonic ]]; then
      exec 17>"$shared_locks/bridge.lock"
      flock -n 17 || { echo "已有 SDK 桥入口运行，请先退出原入口。" >&2; exit 1; }
    fi
    # The previous owner has exited. Unknown lock holders are never killed.
    exec 9>"/tmp/longan-lidar-fusion-${UID}.lock"
    if ! flock -n 9; then
      echo "雷达运行锁仍被占用，取消本次启动。" >&2
      exit 1
    fi
    # The owner alone retains FD 9; children close it, so an orphan cannot keep
    # the startup lock forever. Explicit signals cancel automatic recovery.
    # An operator start never resumes an earlier route: only the supervisor's
    # automatic relaunch (which does not pass through here) keeps this file.
    mkdir -p "$ROOT/runtime"
    rm -f "$ROOT/runtime/goal_queue.json" "$ROOT/runtime/goal_queue.json.tmp"
    export G1_QUEUE_STORE="$ROOT/runtime/goal_queue.json"
    if [[ "$controller" == sonic ]]; then
      # An automatic fusion restart must not replay the previous controller session.
      export G1_QUEUE_STORE=""
    fi
    # Both process trees read the selection from the environment; the tool layer
    # reads the file. An automatic relaunch inherits the same selection.
    export G1_CONTROLLER="$controller" G1_END_EFFECTOR="$end_effector"
    export G1_WORKSPACE_ROOT="$(dirname -- "$ROOT")"
    /usr/bin/python3 "$ROOT/scripts/controller_selection.py" write --root "$ROOT" \
      --controller "$controller" --end-effector "$end_effector" --actuate "$actuate"
    # The actuator bridge is a companion tree of the same owner: it starts first
    # and is not restarted when localization/planning restart, so direct moves
    # keep working while the lidar group comes back.
    companion=()
    if [[ "$actuate" == true || "$controller" == sonic ]]; then
      companion=(--companion "ros2 launch navigation_bridge navigation_bridge.launch.py fusion_mode:=true")
    fi
    # Only the configured G1 #15 receives this optional spatial side service.
    if [[ -r /proc/device-tree/serial-number ]] &&
       [[ "$(tr -d '\0' </proc/device-tree/serial-number)" == 1421426022480 ]]; then
      /usr/bin/python3 "$ROOT/../spatial_memory/scripts/services.py" ensure
    fi
    launch=(/usr/bin/python3 "$ROOT/scripts/g1_process_lifecycle.py" --startup-lock-fd 7 "${companion[@]}" --run-owned "$ROOT"
      -- ros2 launch g1_navigation_bringup fusion.launch.py "actuate:=$actuate" console:=true "${pocket_arguments[@]}" "${localization_arguments[@]}")
    if (( ${#pockets[@]} )); then
      # Keep the collection transition lock until the selected owner is visible
      # with its camera arguments, including before the ROS launch has children.
      exec /usr/bin/python3 -c 'import os, sys; os.set_inheritable(19, False); os.execv(sys.argv[1], sys.argv[1:])' "${launch[@]}"
    fi
    exec "${launch[@]}"
    ;;
  pause|stop)
    # Pause the actuator bridge (works without the lidar group) and the lidar queue.
    # In regular mode the arm outlet interrupts motion and hands back on pause.
    status=1
    timeout 5 ros2 service call /g1/control/pause std_srvs/srv/Trigger '{}' && status=0
    timeout 5 ros2 service call /g1/navigation/pause std_srvs/srv/Trigger '{}' && status=0
    exit "$status"
    ;;
  resume)
    # The lidar queue resumes itself and the bridge; without it, resume the bridge directly.
    timeout 5 ros2 service call /g1/navigation/resume std_srvs/srv/Trigger '{}' ||
      exec timeout 5 ros2 service call /g1/navigation/bridge_resume std_srvs/srv/Trigger '{}'
    ;;
  status) exec ros2 topic echo /g1/navigation/state ;;
  controller-probe)
    # Read-only look at the official controller: prints its motion mode and state
    # machine a few times. Sends no velocity and changes no mode; takes no output
    # lock, so it also runs beside a started stack.
    [[ $# -le 2 && "${2:-5}" =~ ^[0-9]{1,3}$ ]] || { echo "用法：$0 controller-probe [次数]" >&2; exit 2; }
    share="$ROOT/install/navigation_bridge/share/navigation_bridge"
    node="$ROOT/install/navigation_bridge/lib/navigation_bridge/navigation_bridge_sdk_node"
    [[ -x "$node" && -f "$share/config/navigation_bridge_official.yaml" ]] || {
      echo "官方运控出口尚未构建：bash $ROOT/scripts/fusion_control.sh build" >&2; exit 1; }
    read -r interface domain < <(/usr/bin/python3 -c 'import sys, yaml
dds = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))["/**"]["ros__parameters"]["dds"]
print(dds["network_interface"], dds["domain_id"])' "$share/config/navigation_bridge_official.yaml")
    exec "$node" --probe-only true --probe-count "${2:-5}" --interface "$interface" --domain "$domain" \
      --rpc-timeout 1.0
    ;;
  arm-probe)
    # Calls the arm SDK with zero weight only. It never starts an arm trajectory
    # or switches the official controller, and refuses an active arm lease.
    share="$ROOT/install/navigation_bridge/share/navigation_bridge"
    node="$ROOT/install/navigation_bridge/lib/navigation_bridge/g1_arm_sdk_node"
    [[ -x "$node" && -f "$share/config/g1_arm_model.json" ]] || {
      echo "手臂出口尚未构建：bash $ROOT/scripts/fusion_control.sh build" >&2; exit 1; }
    read -r interface domain admission_mode < <(/usr/bin/python3 -c 'import sys, yaml
values = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))["/**"]["ros__parameters"]
dds = values["dds"]
print(dds["network_interface"], dds["domain_id"], values.get("arm_sdk", {}).get("admission_mode", "qualified"))' "$share/config/navigation_bridge_official.yaml")
    exec "$node" --model "$share/config/g1_arm_model.json" \
      --end-effector "${G1_END_EFFECTOR:-rubber_hand}" --admission-mode "$admission_mode" \
      --interface "$interface" --domain "$domain" --probe-only true --probe-count "${2:-12}"
    ;;
  arm-release)
    # --direct: no arm outlet is running (the stack is down or was killed) but the
    # arms may still be held by its last command. Start the arm outlet for this one
    # purpose: take the arms at their measured pose, blend the weight to zero, exit.
    # It publishes on rt/arm_sdk; a running arm outlet holds the lease and refuses it.
    share="$ROOT/install/navigation_bridge/share/navigation_bridge"
    node="$ROOT/install/navigation_bridge/lib/navigation_bridge/g1_arm_sdk_node"
    [[ -x "$node" && -f "$share/config/g1_arm_model.json" ]] || {
      echo "手臂出口尚未构建：bash $ROOT/scripts/fusion_control.sh build" >&2; exit 1; }
    read -r interface domain < <(/usr/bin/python3 -c 'import sys, yaml
dds = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))["/**"]["ros__parameters"]["dds"]
print(dds["network_interface"], dds["domain_id"])' "$share/config/navigation_bridge_official.yaml")
    exec "$node" --model "$share/config/g1_arm_model.json" --interface "$interface" --domain "$domain" \
      --release-and-exit true
    ;;
  *) echo "用法：$0 {build|start [选项]|restart [选项]|shutdown|lifecycle-status|pause|stop|resume|status|controller-probe [次数]|arm-status|arm-probe [10..100]|arm-release [--direct]}；选项：[--actuate|--no-actuate] [--controller custom|official|sonic] [--no-dry-run] [--end-effector rubber_hand|dex3|inspire_dfq] $pocket_usage" >&2; exit 2 ;;
esac
