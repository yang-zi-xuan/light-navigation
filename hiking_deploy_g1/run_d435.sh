#!/usr/bin/env bash
set -e

ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
CONFIG="$ROOT/instinct_onboard/configs/g1_four_policies.yaml"
source "$ROOT/setup_g1_foxy.sh"

python -u "$ROOT/instinct_onboard/scripts/stream_depth_history.py" \
  --config "$CONFIG" \
  --raw-bind tcp://127.0.0.1:5556 \
  --history-bind tcp://127.0.0.1:5557 \
  --color-bind tcp://127.0.0.1:5558 &
CAMERA_PID=$!

cleanup() {
  kill "$CAMERA_PID" 2>/dev/null || true
  wait "$CAMERA_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

sleep 2
kill -0 "$CAMERA_PID"

python -u "$ROOT/instinct_onboard/scripts/g1_multi_policy.py" \
  --config "$CONFIG" \
  "$@"
