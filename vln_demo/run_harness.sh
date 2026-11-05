#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "$ROOT/.env" ]]; then
  set -a
  source "$ROOT/.env"
  set +a
fi
if [[ -f "$ROOT/.api_profiles/active" ]]; then
  IFS= read -r API_PROFILE < "$ROOT/.api_profiles/active"
  case "$API_PROFILE" in
    legacy|legacy-plus|openai-ultrafast|openai-medium-fast|deepseek-flash|lmu-fable-max|lmu-fast|lmu-max-fast|lmu-max-fast-expensive|lmu-com-ultrafast) ;;
    *) echo "Unknown API profile: $API_PROFILE" >&2; exit 1 ;;
  esac
  if [[ ! -f "$ROOT/.api_profiles/$API_PROFILE.env" ]]; then
    echo "Missing local API profile: $API_PROFILE" >&2
    exit 1
  fi
  VLN_API_PROFILE_LABEL=""
  set -a
  source "$ROOT/.api_profiles/$API_PROFILE.env"
  set +a
  echo "API profile: $API_PROFILE; model: ${OPENAI_MODEL:-gpt-6-astra}; reasoning: ${OPENAI_REASONING_EFFORT:-API default}; service tier: ${OPENAI_SERVICE_TIER:-default}" >&2
  if [[ -n "$VLN_API_PROFILE_LABEL" ]]; then
    echo "API profile label: $VLN_API_PROFILE_LABEL" >&2
  fi
fi
HIKING_DEPLOY_ROOT="${HIKING_DEPLOY_ROOT:-/home/unitree/pihai/hiking_deploy_g1}"
ROS_PYTHON="${HIKING_ROS_PYTHON:-$HIKING_DEPLOY_ROOT/.venv/bin/python}"
AGENT_PYTHON="${VLN_AGENT_PYTHON:-$ROOT/.venv-agent/bin/python}"
if [[ ! -x "$AGENT_PYTHON" ]]; then
  AGENT_PYTHON=""
  for candidate in python3.14 python3.13 python3.12 python3.11 python3.10; do
    if command -v "$candidate" >/dev/null 2>&1; then
      AGENT_PYTHON="$(command -v "$candidate")"
      break
    fi
  done
fi
BRIDGE_ENDPOINT="${VLN_SENSOR_BRIDGE_ENDPOINT:-ipc:///tmp/vln_sensor_bridge_${UID}_$$.sock}"

if [[ ! -f "$HIKING_DEPLOY_ROOT/setup_g1_foxy.sh" ]]; then
  echo "Missing hiking deployment setup: $HIKING_DEPLOY_ROOT/setup_g1_foxy.sh" >&2
  exit 1
fi
if [[ ! -x "$ROS_PYTHON" ]]; then
  echo "ROS Python not found: $ROS_PYTHON" >&2
  exit 1
fi
if [[ -z "$AGENT_PYTHON" ]]; then
  echo "No Python >=3.10 found. Install Python 3.11, create .venv-agent, then install requirements-agent.txt." >&2
  echo "Example: python3.11 -m venv .venv-agent && .venv-agent/bin/python -m pip install -r requirements-agent.txt" >&2
  echo "If Python is elsewhere, set VLN_AGENT_PYTHON=/path/to/python." >&2
  exit 1
fi
if ! "$AGENT_PYTHON" -c 'import sys; assert sys.version_info >= (3, 10); import agents, mcp, zmq' >/dev/null 2>&1; then
  echo "Agent Python must be >=3.10 with openai-agents, mcp, and pyzmq installed: $AGENT_PYTHON" >&2
  echo "Install into .venv-agent with: .venv-agent/bin/python -m pip install -r requirements-agent.txt" >&2
  exit 1
fi
export PYTHONPATH="$ROOT${PYTHONPATH:+:$PYTHONPATH}"
if ! "$AGENT_PYTHON" -c 'import os; from agent_harness.agent import OPENAI_API_KEY; raise SystemExit(0 if os.getenv("OPENAI_API_KEY") or (OPENAI_API_KEY and OPENAI_API_KEY != "PASTE_YOUR_OPENAI_API_KEY_HERE") else 1)' >/dev/null 2>&1; then
  echo "OPENAI_API_KEY is not configured. Set it in $ROOT/.env or agent_harness/agent.py." >&2
  exit 1
fi
# ROS Foxy setup scripts reference optional variables before initializing them.
# Keep nounset disabled only while importing that environment, then restore it.
set +u
source "$HIKING_DEPLOY_ROOT/setup_g1_foxy.sh"
# Pocket state/control uses messages from the existing sensor workspace.
# Image and phone tools remain available when that optional workspace is absent.
SENSOR_HUB_SETUP="${SENSOR_HUB_SETUP:-/home/unitree/zixuan.yang-dev/install/local_setup.bash}"
if [[ -f "$SENSOR_HUB_SETUP" ]]; then
  source "$SENSOR_HUB_SETUP"
fi
set -u
export VLN_MOTION_BACKEND="${VLN_MOTION_BACKEND:-lidar}"
if [[ "$VLN_MOTION_BACKEND" == "lidar" ]]; then
  LIDAR_SETUP="${VLN_LIDAR_SETUP:-$ROOT/../lidar_navigation/install/local_setup.bash}"
  if [[ ! -f "$LIDAR_SETUP" ]]; then
    echo "Missing lidar overlay: $LIDAR_SETUP; build ../lidar_navigation first (no navigation nodes are started here)." >&2
    exit 1
  fi
  set +u
  source "$LIDAR_SETUP"
  set -u
elif [[ "$VLN_MOTION_BACKEND" != "direct" ]]; then
  echo "VLN_MOTION_BACKEND must be lidar or direct" >&2
  exit 1
fi
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/vln_ros_logs_${UID}}"
mkdir -p "$ROS_LOG_DIR"
export VLN_SENSOR_BRIDGE_ENDPOINT="$BRIDGE_ENDPOINT"
export HIKING_DEPLOY_ROOT
export HIKING_ROS_PYTHON="$ROS_PYTHON"
export D435_CAMERA_CONTROL_PYTHON="${D435_CAMERA_CONTROL_PYTHON:-$ROS_PYTHON}"
# Preload libgomp so OpenCV can encode phone frames after rclpy has started.
GOMP_LIB="${VLN_LIBGOMP:-/lib/aarch64-linux-gnu/libgomp.so.1}"
BRIDGE_LD_PRELOAD="${LD_PRELOAD:-}"
if [[ -f "$GOMP_LIB" && ":${BRIDGE_LD_PRELOAD}:" != *":${GOMP_LIB}:"* ]]; then
  BRIDGE_LD_PRELOAD="${GOMP_LIB}${BRIDGE_LD_PRELOAD:+:$BRIDGE_LD_PRELOAD}"
fi
LD_PRELOAD="$BRIDGE_LD_PRELOAD" env -u OPENAI_API_KEY "$ROS_PYTHON" -m agent_harness.ros_sensor_bridge &
BRIDGE_PID=$!
cleanup() {
  if [[ -n "${BRIDGE_PID:-}" ]] && kill -0 "$BRIDGE_PID" 2>/dev/null; then
    kill -TERM "$BRIDGE_PID" 2>/dev/null || true
    for _ in $(seq 1 20); do
      kill -0 "$BRIDGE_PID" 2>/dev/null || break
      sleep 0.1
    done
    if kill -0 "$BRIDGE_PID" 2>/dev/null; then
      kill -KILL "$BRIDGE_PID" 2>/dev/null || true
    fi
    wait "$BRIDGE_PID" 2>/dev/null || true
  fi
  if [[ "$BRIDGE_ENDPOINT" == ipc://* ]]; then rm -f -- "${BRIDGE_ENDPOINT#ipc://}"; fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

for _ in $(seq 1 50); do
  if [[ "$BRIDGE_ENDPOINT" == ipc://* && -S "${BRIDGE_ENDPOINT#ipc://}" ]]; then break; fi
  if ! kill -0 "$BRIDGE_PID" 2>/dev/null; then
    echo "ROS sensor bridge exited during startup; check ROS topics and setup." >&2
    exit 1
  fi
  sleep 0.1
done
# One PNG per navigation cycle or chat turn, for offline debugging.
export VLN_TRACE_DIR="${VLN_TRACE_DIR:-$ROOT/traces}"
mkdir -p "$VLN_TRACE_DIR"
"$AGENT_PYTHON" -m agent_harness.trace_recorder "$@"
