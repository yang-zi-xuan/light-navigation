#!/usr/bin/env bash
# Codex owns reasoning; this launcher owns only its optional ROS subscription bridge.
set -euo pipefail

CODEX_VLN_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CODEX_WORKSPACE="$(cd -- "$CODEX_VLN_DIR/.." && pwd)"
backend="lidar"
mode="mcp"
attach_endpoint=""
service_action=""
usage() {
  cat <<'USAGE'
Usage: run_codex.sh [--backend lidar|direct] [--attach ENDPOINT]
       run_codex.sh [--backend lidar|direct] --cli [CLI arguments...]
       run_codex.sh [--backend lidar|direct] --bridge-only
       run_codex.sh --bridge-service install|start|stop|status|uninstall

MCP starts its own ROS subscription bridge unless --attach is supplied.
CLI only attaches; its default is ipc:///tmp/longan_codex_bridge.sock.
--bridge-only runs a persistent bridge at that default endpoint, or at
VLN_SENSOR_BRIDGE_ENDPOINT. It does not start sensors or the controller.
--bridge-service manages robot-navigation-bridge.service with systemd --user.
Install enables it across logins; it never starts navigation or motion.
Use -- before CLI arguments that overlap launcher options.

VLN_CODEX_PYTHON selects Python >=3.10 with requirements-codex.txt installed.
HIKING_ROS_PYTHON optionally selects the ROS Foxy Python interpreter.
USAGE
}
while [[ $# -gt 0 ]]; do
  case "$1" in
    --backend)
      [[ $# -ge 2 ]] || { echo "--backend requires lidar or direct" >&2; exit 2; }
      backend="$2"; shift 2 ;;
    --attach)
      [[ $# -ge 2 && -n "$2" ]] || { echo "--attach requires an endpoint" >&2; exit 2; }
      attach_endpoint="$2"; shift 2 ;;
    --cli) mode="cli"; shift ;;
    --bridge-only) mode="bridge"; shift ;;
    --bridge-service)
      [[ $# -ge 2 ]] || { echo "--bridge-service requires an action" >&2; exit 2; }
      mode="service"; service_action="$2"; shift 2 ;;
    --help|-h) usage; exit 0 ;;
    --) shift; break ;;
    *)
      if [[ "$mode" == "cli" ]]; then break; fi
      echo "Unknown launcher argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done
case "$backend" in lidar|direct) ;; *) echo "--backend must be lidar or direct" >&2; exit 2 ;; esac
if [[ "$mode" == "bridge" && -n "$attach_endpoint" ]]; then
  echo "--bridge-only cannot attach to another bridge" >&2
  exit 2
fi
if [[ "$mode" == "service" && ( "$backend" != "lidar" || -n "$attach_endpoint" ) ]]; then
  echo "The managed subscription bridge supports lidar only and cannot use --attach." >&2
  exit 2
fi
if [[ "$mode" != "cli" && $# -gt 0 ]]; then
  echo "Only --cli accepts trailing command arguments" >&2
  exit 2
fi
export VLN_MOTION_BACKEND="$backend"
export PYTHONPATH="$CODEX_VLN_DIR${PYTHONPATH:+:$PYTHONPATH}"
# The lidar start entry records the locomotion controller it was started with.
# The tool set, walking calibration and manual of this connection follow it.
export LONGAN_CONTROLLER_FILE="${LONGAN_CONTROLLER_FILE:-$CODEX_WORKSPACE/lidar_navigation/runtime/controller.json}"
# Neither environment/profile files nor the API harness are loaded here.
export D435_AUTO_ACQUIRE=0

if [[ "$mode" != "bridge" ]]; then
  CODEX_PYTHON="${VLN_CODEX_PYTHON:-$CODEX_VLN_DIR/.venv-codex/bin/python}"
  if [[ ! -x "$CODEX_PYTHON" && -z "${VLN_CODEX_PYTHON:-}" ]]; then
    CODEX_PYTHON="$CODEX_VLN_DIR/.venv-agent/bin/python"
  fi
  if [[ ! -x "$CODEX_PYTHON" ]]; then
    echo "Codex Python not found: $CODEX_PYTHON" >&2
    echo "Create .venv-codex with Python >=3.10 and install requirements-codex.txt." >&2
    exit 1
  fi
  "$CODEX_PYTHON" -c 'import sys; assert sys.version_info >= (3, 10); import mcp, zmq, numpy, PIL, jsonschema; from importlib.metadata import version; assert (2, 3) <= tuple(map(int, version("mcp").split(".")[:2])) < (3, 0)' >&2
fi

if [[ "$mode" == "service" ]]; then
  exec "$CODEX_PYTHON" -m agent_harness.codex_bridge_service "$service_action"
fi

if [[ "$mode" == "cli" || -n "$attach_endpoint" ]]; then
  export VLN_SENSOR_BRIDGE_ENDPOINT="${attach_endpoint:-${VLN_SENSOR_BRIDGE_ENDPOINT:-ipc:///tmp/longan_codex_bridge.sock}}"
  module="agent_harness.codex_mcp"
  [[ "$mode" != "cli" ]] || module="agent_harness.codex_cli"
  exec "$CODEX_PYTHON" -m "$module" "$@"
fi

CODEX_DEPLOY_ROOT="$CODEX_WORKSPACE/hiking_deploy_g1"
CODEX_ROS_PYTHON="${HIKING_ROS_PYTHON:-$CODEX_DEPLOY_ROOT/.venv/bin/python}"
CODEX_SENSOR_SETUP="$CODEX_WORKSPACE/zixuan.yang-dev/install/local_setup.bash"
CODEX_LIDAR_SETUP="$CODEX_WORKSPACE/lidar_navigation/install/local_setup.bash"
for required_path in "$CODEX_DEPLOY_ROOT/setup_g1_foxy.sh" "$CODEX_SENSOR_SETUP"; do
  if [[ ! -f "$required_path" ]]; then
    echo "Missing local setup: $required_path; build this workspace first, or use --attach." >&2
    exit 1
  fi
done
if [[ ! -x "$CODEX_ROS_PYTHON" ]]; then
  echo "ROS Foxy Python not found: $CODEX_ROS_PYTHON" >&2
  exit 1
fi
if [[ "$backend" == "lidar" && ! -f "$CODEX_LIDAR_SETUP" ]]; then
  echo "Missing local lidar overlay: $CODEX_LIDAR_SETUP; build lidar_navigation first." >&2
  exit 1
fi
# setup_g1_foxy.sh uses ROOT internally. Our paths are deliberately distinct.
set +u
source "$CODEX_DEPLOY_ROOT/setup_g1_foxy.sh" >&2
source "$CODEX_SENSOR_SETUP" >&2
if [[ "$backend" == "lidar" ]]; then source "$CODEX_LIDAR_SETUP" >&2; fi
set -u
export PYTHONPATH="$CODEX_VLN_DIR${PYTHONPATH:+:$PYTHONPATH}"
export HIKING_DEPLOY_ROOT="$CODEX_DEPLOY_ROOT"
export HIKING_ROS_PYTHON="$CODEX_ROS_PYTHON"
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/longan_codex_ros_logs_${UID}}"
mkdir -p -- "$ROS_LOG_DIR"
CODEX_GOMP="${VLN_LIBGOMP:-/lib/aarch64-linux-gnu/libgomp.so.1}"
CODEX_BRIDGE_PRELOAD="${LD_PRELOAD:-}"
if [[ -f "$CODEX_GOMP" && ":${CODEX_BRIDGE_PRELOAD}:" != *":${CODEX_GOMP}:"* ]]; then
  CODEX_BRIDGE_PRELOAD="${CODEX_GOMP}${CODEX_BRIDGE_PRELOAD:+:$CODEX_BRIDGE_PRELOAD}"
fi
if [[ "$mode" == "bridge" ]]; then
  source "$CODEX_WORKSPACE/cpu_scheduler/enroll.sh"
  astra_cpu_enroll background
  export VLN_SENSOR_BRIDGE_ENDPOINT="${VLN_SENSOR_BRIDGE_ENDPOINT:-ipc:///tmp/longan_codex_bridge.sock}"
  # A second launch must not unlink/rebind the running bridge's IPC endpoint.
  CODEX_ENDPOINT_HASH="$(printf '%s' "$VLN_SENSOR_BRIDGE_ENDPOINT" | sha256sum)"
  CODEX_ENDPOINT_HASH="${CODEX_ENDPOINT_HASH%% *}"
  # systemd user services and CLI shells can have different XDG_RUNTIME_DIR.
  # They must still contend for the same endpoint lock before ZMQ can bind.
  CODEX_LOCK_DIR="/tmp/longan-codex-${UID}"
  mkdir -p -- "$CODEX_LOCK_DIR"
  chmod 700 -- "$CODEX_LOCK_DIR"
  exec 9>"$CODEX_LOCK_DIR/bridge-$CODEX_ENDPOINT_HASH.lock"
  if ! flock -n 9; then
    echo "A Codex bridge already owns $VLN_SENSOR_BRIDGE_ENDPOINT; use --attach." >&2
    exit 73
  fi
  exec env -u OPENAI_API_KEY LD_PRELOAD="$CODEX_BRIDGE_PRELOAD" \
    "$CODEX_ROS_PYTHON" -m agent_harness.ros_sensor_bridge 1>&2
fi

# A private directory guarantees ownership; never unlink another bridge's socket.
CODEX_BRIDGE_DIR="$(mktemp -d /tmp/longan-codex-bridge.XXXXXXXX)"
export VLN_SENSOR_BRIDGE_ENDPOINT="ipc://$CODEX_BRIDGE_DIR/bridge.sock"
CODEX_BRIDGE_PID=""
CODEX_MCP_PID=""
stop_owned_child() {
  local child_pid="$1"
  local wait_attempts="$2"
  if [[ -n "$child_pid" ]] && kill -0 "$child_pid" 2>/dev/null; then
    kill -TERM "$child_pid" 2>/dev/null || true
    for (( attempt=0; attempt<wait_attempts; attempt++ )); do
      kill -0 "$child_pid" 2>/dev/null || break
      sleep 0.1
    done
    if kill -0 "$child_pid" 2>/dev/null; then kill -KILL "$child_pid" 2>/dev/null || true; fi
    wait "$child_pid" 2>/dev/null || true
  fi
}
cleanup() {
  # MCP fences/stops its own outstanding command through the still-live bridge.
  stop_owned_child "$CODEX_MCP_PID" 60
  stop_owned_child "$CODEX_BRIDGE_PID" 20
  rm -f -- "$CODEX_BRIDGE_DIR/bridge.sock"
  rmdir -- "$CODEX_BRIDGE_DIR" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
env -u OPENAI_API_KEY LD_PRELOAD="$CODEX_BRIDGE_PRELOAD" \
  "$CODEX_ROS_PYTHON" -m agent_harness.ros_sensor_bridge 1>&2 &
CODEX_BRIDGE_PID=$!
bridge_ready=0
for (( attempt=0; attempt<50; attempt++ )); do
  if ! kill -0 "$CODEX_BRIDGE_PID" 2>/dev/null; then
    echo "ROS subscription bridge exited during startup." >&2
    exit 1
  fi
  if [[ -S "$CODEX_BRIDGE_DIR/bridge.sock" ]]; then bridge_ready=1; break; fi
  sleep 0.1
done
if [[ "$bridge_ready" != 1 ]]; then
  echo "ROS subscription bridge did not become ready within 5 seconds." >&2
  exit 1
fi
# Preserve MCP stdin while allowing traps to reap both children promptly.
"$CODEX_PYTHON" -m agent_harness.codex_mcp <&0 &
CODEX_MCP_PID=$!
CODEX_MCP_EXIT=0
wait "$CODEX_MCP_PID" || CODEX_MCP_EXIT=$?
CODEX_MCP_PID=""
exit "$CODEX_MCP_EXIT"
