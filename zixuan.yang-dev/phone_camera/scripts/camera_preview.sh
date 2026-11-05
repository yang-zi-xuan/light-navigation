#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "$0")" && pwd)/common.sh"
serial=""; facing="back"; camera_id=""; size="1280x720"; fps="30"; record=""; no_window=0; extra=()
usage() { echo "用法：$0 [--facing front|back] [--camera-id ID] [--size WxH] [--fps N] [--record FILE] [--no-window] [--serial SERIAL] [scrcpy选项...]"; }
while [[ $# -gt 0 ]]; do
  case "$1" in
    --serial) serial="$2"; shift 2;;
    --facing) facing="$2"; shift 2;;
    --camera-id) camera_id="$2"; shift 2;;
    --size) size="$2"; shift 2;;
    --fps) fps="$2"; shift 2;;
    --record) record="$2"; shift 2;;
    --no-window) no_window=1; shift;;
    -h|--help) usage; exit 0;;
    --) shift; extra+=("$@"); break;;
    *) extra+=("$1"); shift;;
  esac
done
case "$facing" in front|back|external|any) ;; *) echo "错误：--facing 必须是 front/back/external/any" >&2; exit 2;; esac
serial="$(select_device "$serial")"
args=(-s "$serial" --video-source=camera --camera-size="$size" --camera-fps="$fps" --no-audio)
if [[ -n "$camera_id" ]]; then args+=(--camera-id="$camera_id"); else args+=(--camera-facing="$facing"); fi
if (( no_window )); then args+=(--no-playback --no-window --no-control); fi
if [[ -n "$record" ]]; then mkdir -p "$(dirname "$record")"; args+=(--record="$record"); fi
exec "$SCRCPY" "${args[@]}" "${extra[@]}"
