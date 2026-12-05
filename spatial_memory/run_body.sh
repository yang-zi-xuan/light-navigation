#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
source "$ROOT/env.sh"
source "$ROOT/../operations/cpu_scheduler/enroll.sh"
astra_cpu_enroll background

# Waiting launchers remain shells. The new Python owner releases the transition lock.
mkdir -p "$ROOT/../.runtime"
exec 9>"$ROOT/../.runtime/body-start.lock"
if ! flock -w 14 9; then
    echo "机体反馈正在切换，本次未启动。" >&2
    exit 73
fi
exec /usr/bin/python3 -B "$ROOT/body_launcher.py" 9 "$@"
