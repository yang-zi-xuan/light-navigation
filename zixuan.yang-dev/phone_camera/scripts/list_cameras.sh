#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "$0")" && pwd)/common.sh"
serial=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --serial) serial="$2"; shift 2;;
    -h|--help) echo "用法：$0 [--serial SERIAL]"; exit 0;;
    *) echo "未知参数：$1" >&2; exit 2;;
  esac
done
serial="$(select_device "$serial")"
exec "$SCRCPY" -s "$serial" --list-camera-sizes
