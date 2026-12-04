#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export G1_DDS_CONFIG="$ROOT/config/g1_15_cyclonedds.xml"
arguments=()
# Reuse the existing pure-LIO session after checking its board, owner and domain.
if systemctl --user is-active --quiet astra-spatial-lio; then
    arguments+=(--reuse-owned-lio)
fi
exec bash "$ROOT/scripts/fusion_control.sh" start --no-actuate "${arguments[@]}"
