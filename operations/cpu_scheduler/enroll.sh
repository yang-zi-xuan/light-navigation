#!/usr/bin/env bash
# Sourced by launchers: migrate the calling shell before it spawns workloads.
# cgroup membership survives exec/fork; no wrapper process, PID or lock changes.
astra_cpu_enroll() {
  local role="$1" scheduler_root scheduler_program role_help
  scheduler_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
  scheduler_program="$scheduler_root/scheduler.py"
  if [[ -e /etc/astra-cpu-scheduler.json || -L /etc/astra-cpu-scheduler.json ]]; then
    scheduler_program=/usr/local/lib/astra-cpu-scheduler/scheduler.py
    if [[ "$role" == localization || "$role" == navigation || "$role" == realtime-audio || "$role" == realtime-video ]]; then
      role_help=$(/usr/bin/python3 "$scheduler_program" join --help) || return
      if [[ "$role" == localization && "$role_help" != *localization* && "$role_help" == *radar* ]]; then
        role=radar
        echo '[CPU 调度] 系统调度器使用 radar 组运行定位。' >&2
      fi
      if [[ ( "$role" == realtime-audio || "$role" == realtime-video ) && "$role_help" != *"$role"* ]]; then
        case "$role" in
          realtime-audio) role=navigation ;;
          realtime-video) role=phone ;;
        esac
        echo "[CPU 调度] 系统调度器使用兼容角色 $role。" >&2
      fi
      if [[ "$role" == navigation && "$role_help" != *navigation* ]]; then
        # Version 1 installations can serve the new bridge until the administrator upgrades.
        role=phone
        echo '[CPU 调度] 系统调度器尚未支持 navigation，暂用采集组。' >&2
      fi
    fi
  fi
  /usr/bin/python3 "$scheduler_program" join "$role" --pid "$$"
}
