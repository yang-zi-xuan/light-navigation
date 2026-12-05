#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
DEPLOY_ROOT="$(cd -- "$ROOT/../../hiking_deploy_g1" && pwd)"
export HIKING_DEPLOY_ROOT="$DEPLOY_ROOT"
PYTHON="${RECORDER_PYTHON:-$DEPLOY_ROOT/.venv/bin/python}"
exec "$PYTHON" -u "$ROOT/record.py" "$@"
