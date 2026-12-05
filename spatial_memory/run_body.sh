#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$ROOT/env.sh"
source "$ROOT/../operations/cpu_scheduler/enroll.sh"
astra_cpu_enroll background
exec /usr/bin/python3 "$ROOT/install/g1_spatial_memory/lib/g1_spatial_memory/g1_body_model" "$@"
