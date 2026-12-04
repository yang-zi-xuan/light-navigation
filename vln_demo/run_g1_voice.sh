#!/usr/bin/env bash
set -euo pipefail

demo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
workspace=$(dirname -- "$demo")
runtime="${G1_VOICE_RUNTIME:-$workspace/.runtime/g1-voice}"
socket="${G1_VOICE_SOCKET:-$runtime/service.sock}"
mcp_python="${G1_VOICE_MCP_PYTHON:-$demo/.venv-codex/bin/python}"
export PYTHONPATH="$demo${PYTHONPATH:+:$PYTHONPATH}"

case "${1:-}" in
  service)
    shift
    voice_python="${G1_VOICE_PYTHON:-$runtime/venv/bin/python}"
    if [[ ! -x "$voice_python" ]]; then
      echo "G1 voice: Python environment missing at $voice_python" >&2
      exit 1
    fi
    args=(--socket "$socket" --model-dir "${G1_VOICE_MODEL_DIR:-$runtime/model}"
          --speaker-helper "${G1_VOICE_SPEAKER:-$runtime/build/g1_voice_speaker}"
          --interface "${G1_VOICE_INTERFACE:-eth0}")
    if [[ -n "${G1_VOICE_USB_DEVICE:-}" ]]; then
      args+=(--usb-device "$G1_VOICE_USB_DEVICE")
    fi
    exec "$voice_python" -m agent_harness.g1_voice_service "${args[@]}" "$@"
    ;;
  mcp)
    shift
    exec "$mcp_python" -m agent_harness.g1_voice_mcp --socket "$socket" "$@"
    ;;
  *)
    echo "Usage: bash $0 {service|mcp} [options]" >&2
    exit 2
    ;;
esac
