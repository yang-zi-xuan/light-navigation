#!/usr/bin/env bash
# Sourced by launchers: migrate the calling shell before it spawns workloads.
# cgroup membership survives exec/fork; no wrapper process, PID or lock changes.
astra_cpu_enroll() {
  local scheduler_root scheduler_program
  scheduler_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
  scheduler_program="$scheduler_root/scheduler.py"
  if [[ -e /etc/astra-cpu-scheduler.json || -L /etc/astra-cpu-scheduler.json ]]; then
    scheduler_program=/usr/local/lib/astra-cpu-scheduler/scheduler.py
  fi
  /usr/bin/python3 "$scheduler_program" join "$1" --pid "$$"
}
