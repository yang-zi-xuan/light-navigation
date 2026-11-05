#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export G1_DDS_CONFIG="$ROOT/config/g1_15_cyclonedds.xml"
exec bash "$ROOT/scripts/fusion_control.sh" start --no-actuate
