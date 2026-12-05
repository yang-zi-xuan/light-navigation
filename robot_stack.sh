#!/usr/bin/env bash
# G1 #15 camera and read-only feedback services.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ACT="${1:-status}"
UNITS=(astra-sensors astra-spatial-body)
start_unit() {
  local unit="$1"; shift
  if systemctl --user is-active --quiet "$unit"; then
    echo "$unit 已运行，保持现有进程。"
    return
  fi
  # A live shared-camera owner can keep a stopped transient unit loaded.
  if [[ "$(systemctl --user show "$unit" -p LoadState --value)" == loaded ]]; then
    systemctl --user start "$unit"
    return
  fi
  local properties=(--property=Restart=no --property=KillSignal=SIGINT --property=TimeoutStopSec=30)
  # ROS launch forwards SIGINT to its own nodes; the shared camera manager
  # releases this owner and preserves a separate controller/recorder owner.
  if [[ "$unit" == astra-sensors ]]; then
    properties+=(--property=KillMode=process)
    properties+=(--setenv="G1_SENSOR_CONFIG=$ROOT/zixuan.yang-dev/sensor_hub/config/sensors_g1_15_navigation.yaml")
  fi
  systemd-run --user --unit="$unit" "${properties[@]}" \
    /bin/bash "$@"
}
case "$ACT" in
 body-reload)
  if [[ ! -x "$ROOT/spatial_memory/install/g1_spatial_memory/lib/g1_spatial_memory/g1_body_model" ]]; then
    echo "请先构建机体反馈：bash $ROOT/spatial_memory/build.sh" >&2
    exit 1
  fi
  if systemctl --user is-active --quiet astra-spatial-body; then
    systemctl --user stop astra-spatial-body
  fi
  start_unit astra-spatial-body "$ROOT/spatial_memory/run_body.sh"
  ;;
 start)
  serial="$(tr -d '\0' </sys/firmware/devicetree/base/serial-number)"
  [[ "$serial" == 1421426022480 ]] || { echo "仅适用于已配置的新 G1 #15。" >&2; exit 2; }
  # Check scheduling before replacing the phone-only collection profile.
  source "$ROOT/cpu_scheduler/enroll.sh"
  astra_cpu_enroll background
  # The phone-only profile and the combined profile share the collection lock.
  if systemctl --user is-active --quiet astra-phone-sensors; then
    systemctl --user stop astra-phone-sensors
  fi
  start_unit astra-sensors "$ROOT/run_g1_15_sensors.sh"
  if [[ -x "$ROOT/spatial_memory/install/g1_spatial_memory/lib/g1_spatial_memory/g1_body_model" ]]; then
    start_unit astra-spatial-body "$ROOT/spatial_memory/run_body.sh"
  fi
  # Existing MCP sensor service: read-only until an explicit tool command.
  systemctl --user start robot-navigation-bridge.service
  echo "已启动采集与工具桥。用 status / logs 查看。"
  ;;
 stop)
  # Only these owned units; never pkill unrelated controllers or cameras.
  for unit in "${UNITS[@]}"; do
    if systemctl --user is-active --quiet "$unit"; then systemctl --user stop "$unit"; fi
  done
  echo "本脚本的采集和机体反馈已停止。"
  ;;
 status)
  for unit in "${UNITS[@]}" robot-navigation-bridge; do
    echo "--- $unit ---"
    systemctl --user show "$unit" -p ActiveState -p SubState -p MainPID -p ExecMainStatus
  done
  ;;
 logs)
  exec journalctl --user-unit=astra-sensors --user-unit=astra-spatial-body \
    --user-unit=robot-navigation-bridge -n 80 -f
  ;;
 *) echo "用法：bash $0 {start|status|logs|stop|body-reload}" >&2; exit 2 ;;
esac
