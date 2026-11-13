#!/usr/bin/env bash
# Jev watcher: reads camera frames from the running sensor bridge and asks
# TypeSafe Jev about them. Starts no sensors and sends no motion commands.
# Usage: bash run_jev_watch.sh [--once | --status | --replay DIR | --test] [watch.py options...]
set -euo pipefail
JEV_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ASTRA_ROOT="$(cd -- "$JEV_DIR/.." && pwd)"
# The same interpreter as the MCP server: it already has pyzmq and Pillow.
JEV_PYTHON="${JEV_WATCH_PYTHON:-$ASTRA_ROOT/vln_demo/.venv-codex/bin/python}"
if [[ ! -x "$JEV_PYTHON" ]]; then
  echo "Python not found: $JEV_PYTHON (set JEV_WATCH_PYTHON)" >&2
  exit 1
fi
if [[ "${1:-}" == "--test" ]]; then
  cd -- "$JEV_DIR"
  exec "$JEV_PYTHON" -m unittest test_watch
fi
# The caller's directory is kept so that a relative --replay path resolves.
# One-shot commands finish at once; only the long-running watcher is enrolled,
# so that it yields the CPU to control, radar and the phone under load.
case " $* " in
  *" --once "*|*" --status "*|*" --help "*|*" -h "*) ;;
  *)
    source "$ASTRA_ROOT/cpu_scheduler/enroll.sh"
    astra_cpu_enroll background
    ;;
esac
exec "$JEV_PYTHON" "$JEV_DIR/watch.py" "$@"
