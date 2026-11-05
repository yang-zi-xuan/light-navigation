#!/usr/bin/env bash
# Longan complete lidar/navigation entry, including the installed jiarun console.
set -euo pipefail
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
action=${1:-start}
case "$action" in
  start|restart|shutdown)
    exec bash "$script_dir/fusion_control.sh" "$@"
    ;;
  status)
    [[ $# == 1 ]] || { echo "Usage: $0 status" >&2; exit 2; }
    exec bash "$script_dir/fusion_control.sh" lifecycle-status
    ;;
  *) echo "Usage: $0 {start|restart|shutdown|status} [--actuate|--no-actuate]" >&2; exit 2;;
esac
