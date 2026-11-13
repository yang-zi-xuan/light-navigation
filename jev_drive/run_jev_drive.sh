#!/usr/bin/env bash
# Jev drive: a vision-only walking experiment. The chest camera picture, a task
# and rules go to TypeSafe Jev; Jev picks one movement per step. Starts no
# sensors. Moves the robot only when --go is given.
# Usage: bash run_jev_drive.sh --task "..." [--rule "..."] [--go] [drive.py options...]
#        bash run_jev_drive.sh --task "..." --replay DIR [-n N]
#        bash run_jev_drive.sh --test
set -euo pipefail
JEV_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ASTRA_ROOT="$(cd -- "$JEV_DIR/.." && pwd)"
# The same interpreter as the MCP server: it already has pyzmq and Pillow.
JEV_PYTHON="${JEV_DRIVE_PYTHON:-$ASTRA_ROOT/vln_demo/.venv-codex/bin/python}"
if [[ ! -x "$JEV_PYTHON" ]]; then
  echo "Python not found: $JEV_PYTHON (set JEV_DRIVE_PYTHON)" >&2
  exit 1
fi
# jev_watch: the Jev client and the stairs question. vln_demo: the calibrated
# table that turns a speed and a time into joystick values.
export PYTHONPATH="$JEV_DIR:$ASTRA_ROOT/jev_watch:$ASTRA_ROOT/vln_demo"
if [[ "${1:-}" == "--test" ]]; then
  cd -- "$JEV_DIR"
  exec "$JEV_PYTHON" -m unittest test_drive
fi
case " $* " in
  *" --help "*|*" -h "*) ;;
  *)
    # The same CPU group as the sensor bridge this talks through.
    source "$ASTRA_ROOT/cpu_scheduler/enroll.sh"
    astra_cpu_enroll background
    ;;
esac
# The caller's directory is kept so that a relative --replay path resolves.
exec "$JEV_PYTHON" "$JEV_DIR/drive.py" "$@"
