#!/usr/bin/env bash
set -euo pipefail
ARCHIVE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ARCHIVE_ROOT/cpu_scheduler/enroll.sh"
astra_cpu_enroll background
exec /usr/bin/python3 "$ARCHIVE_ROOT/conversation_archive/archive.py" "$@"
