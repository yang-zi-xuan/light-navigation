#!/usr/bin/env bash
# Compatibility filename; use this workspace's local console package only.
set -eo pipefail
[[ $# == 0 || ( $# == 1 && ( "$1" == --check-only || "$1" == --check-config ) ) ]] || { echo "Usage: $0 [--check-only|--check-config]" >&2; exit 2; }
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
workspace=${G1_CONSOLE_WORKSPACE:-$HOME/jiarun/G1_of_Astra_ws}
workspace=$(cd -- "$workspace" && pwd -P)
install_root=${G1_CONSOLE_INSTALL_ROOT:-$workspace/install}
prefix="$install_root/g1_console"
share="$prefix/share/g1_console"
console_python=${G1_CONSOLE_PYTHON:-$workspace/.venv/bin/python}
port=${G1_CONSOLE_PORT:-8875}
goals=${G1_CONSOLE_ENABLE_GOALS:-false}
[[ "$goals" == true || "$goals" == false ]] || { echo "G1_CONSOLE_ENABLE_GOALS must be true or false" >&2; exit 2; }
web_root="$share/web/dist"
astra_web="$ROOT/../spatial_memory/install/console-web"
if [[ "$workspace" == "$HOME/jiarun/G1_of_Astra_ws" && -z "${G1_CONSOLE_INSTALL_ROOT:-}" && -f "$astra_web/index.html" ]]; then
  web_root="$astra_web"
fi
for required in "$share/package.bash" "$share/package.xml" "$share/launch/console.launch.py" \
                "$share/config/observe.yaml" "$web_root/index.html"; do
  [[ -f "$required" ]] || { echo "Missing local console file: $required" >&2; exit 1; }
done
[[ -x "$console_python" ]] || { echo "Missing console Python: $console_python" >&2; exit 1; }
# Import this one package only; keep the caller's navigation overlay and domain.
export COLCON_CURRENT_PREFIX="$prefix"
source "$share/package.bash"
unset COLCON_CURRENT_PREFIX
export G1_CONSOLE_PYTHON="$console_python"
"$console_python" - "$workspace" "$prefix" "$share" "$port" "${1:-}" <<'PYCODE'
from pathlib import Path
import importlib.util
import socket
import sys

workspace, prefix, share = [Path(value).resolve() for value in sys.argv[1:4]]
raw_port = sys.argv[4]
if not raw_port.isdecimal() or not 1024 <= int(raw_port) <= 65535:
    raise SystemExit('G1_CONSOLE_PORT must be an integer from 1024 to 65535')
module = importlib.util.find_spec('g1_console.server')
if module is None or module.origin is None:
    raise SystemExit('The selected Python cannot locate the local console server')
origin = Path(module.origin).resolve()
# A symlink-install can point to an independently validated candidate source.
expected_source = (share / 'package.xml').resolve().parent / 'g1_console/server.py'
if origin != expected_source.resolve() and not any(parent == base for base in (workspace, prefix) for parent in origin.parents):
    raise SystemExit('The selected console module is outside the selected local installation')
if sys.argv[5] == '--check-config':
    raise SystemExit(0)
with socket.socket() as probe:
    probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        probe.bind(('127.0.0.1', int(raw_port)))
    except OSError as error:
        raise SystemExit('Console port is already occupied; existing server unchanged: ' + str(error))
PYCODE
[[ $# == 0 ]] || exit 0
web_index=$(readlink -f -- "$web_root/index.html")
goal_flag=--disable-goals
[[ "$goals" != true ]] || goal_flag=--enable-goals
exec "$console_python" -m g1_console.server --profile "$share/config/observe.yaml" \
  --port "$port" --web-root "${web_index%/*}" "$goal_flag"
