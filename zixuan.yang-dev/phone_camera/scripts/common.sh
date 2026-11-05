#!/usr/bin/env bash
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCRCPY="$ROOT_DIR/bin/scrcpy"
SERVER="$ROOT_DIR/bin/scrcpy-server"
export SCRCPY_SERVER_PATH="$SERVER"
if ! command -v adb >/dev/null 2>&1; then
  echo "错误：未找到 adb，请先安装 Android platform-tools。" >&2
  exit 127
fi
if [[ ! -x "$SCRCPY" || ! -f "$SERVER" ]]; then
  echo "错误：scrcpy 本地构建文件不完整，请重新构建。" >&2
  exit 1
fi
select_device() {
  local requested="${1:-}"
  if [[ -n "$requested" ]]; then
    printf '%s\n' "$requested"
    return
  fi
  mapfile -t devices < <(adb devices | awk '$2 == "device" && $1 !~ /^emulator-/ {print $1}')
  if (( ${#devices[@]} == 0 )); then
    echo "错误：没有找到已授权的实体 Android 手机。" >&2
    adb devices -l >&2 || true
    exit 1
  fi
  if (( ${#devices[@]} > 1 )); then
    echo "错误：找到多台实体手机，请用 --serial 指定。" >&2
    printf '  %s\n' "${devices[@]}" >&2
    exit 2
  fi
  printf '%s\n' "${devices[0]}"
}
