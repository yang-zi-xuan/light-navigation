#!/usr/bin/env bash
set -euo pipefail
ARCHIVE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ARCHIVE_ROOT="$(cd -- "$ARCHIVE_DIR/../.." && pwd)"
source "$ARCHIVE_ROOT/operations/cpu_scheduler/enroll.sh"
astra_cpu_enroll background
exec /usr/bin/python3 "$ARCHIVE_DIR/archive.py" "$@"
