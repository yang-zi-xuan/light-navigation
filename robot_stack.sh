#!/usr/bin/env bash
# New G1 #15 sensing/localization stack. Does not start motor output.
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ACT="${1:-status}"
UNITS=(astra-mid360s astra-lidar-observe astra-sensors astra-spatial-memory astra-spatial-body astra-spatial-query)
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
 spatial-mcp) exec /usr/bin/python3 "$ROOT/spatial_memory/scripts/services.py" mcp ;;
 spatial-status) exec /usr/bin/python3 "$ROOT/spatial_memory/scripts/services.py" status ;;
 spatial-query-start) exec /usr/bin/python3 "$ROOT/spatial_memory/scripts/services.py" query-start ;;
 spatial-query-stop) exec /usr/bin/python3 "$ROOT/spatial_memory/scripts/services.py" query-stop ;;
 body-reload) exec /usr/bin/python3 "$ROOT/spatial_memory/scripts/services.py" body-reload ;;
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
  start_unit astra-mid360s "$ROOT/lidar_navigation/scripts/start_g1_15_mid360s.sh"
  start_unit astra-lidar-observe "$ROOT/lidar_navigation/scripts/start_g1_15_observe.sh"
  start_unit astra-sensors "$ROOT/run_g1_15_sensors.sh"
  /usr/bin/python3 "$ROOT/spatial_memory/scripts/services.py" ensure
  # Existing MCP sensor service: read-only until an explicit tool command.
  systemctl --user start robot-navigation-bridge.service
  echo "已启动采集与雷达定位（actuate=false）。正在初始化；用 status / logs 查看。"
  ;;
 stop)
  /usr/bin/python3 "$ROOT/spatial_memory/scripts/services.py" stop
  # Only these owned units; never pkill unrelated controllers or cameras.
  for unit in astra-sensors astra-lidar-observe astra-mid360s; do
    if systemctl --user is-active --quiet "$unit"; then systemctl --user stop "$unit"; fi
  done
  echo "本脚本的采集/定位已停止。独立运控与 Codex 常驻桥未被重启或停止。"
  ;;
 status)
  for unit in "${UNITS[@]}" robot-navigation-bridge; do
    echo "--- $unit ---"
    systemctl --user show "$unit" -p ActiveState -p SubState -p MainPID -p ExecMainStatus
  done
  ;;
 logs)
  exec journalctl --user-unit=astra-mid360s --user-unit=astra-lidar-observe \
    --user-unit=astra-sensors --user-unit=astra-spatial-memory --user-unit=astra-spatial-body \
    --user-unit=astra-spatial-query --user-unit=robot-navigation-bridge -n 80 -f
  ;;
 *) echo "用法：bash $0 {start|status|logs|stop|spatial-status|spatial-query-start|spatial-query-stop|body-reload|spatial-mcp}" >&2; exit 2 ;;
esac
