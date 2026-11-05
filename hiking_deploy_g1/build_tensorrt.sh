#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 [--config config.yaml] [--policy NAME] [--fp16]"
  echo "       $0 <input.onnx> <output.engine> [calibration.npz]"
  echo "Without positional paths, build the policy selected in g1_four_policies.yaml."
  echo "Builds output.engine (FP32) and output.fp16.engine."
  echo "Pass calibration.npz to also build output.int8.engine."
  echo "Calibration NPZ: ONNX input names mapped to preprocessed samples [N, *input_shape]."
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi
if [[ $# -eq 0 || "${1:-}" == --* ]]; then
  script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
  exec "$script_dir/.venv/bin/python" "$script_dir/instinct_onboard/scripts/build_tensorrt.py" "$@"
fi
if [[ $# -lt 2 || $# -gt 3 ]]; then
  usage >&2
  exit 2
fi

onnx_path=$1
engine_path=$2
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
calibration_path=${3:-}
trtexec=/usr/src/tensorrt/bin/trtexec

if [[ ! -f "$onnx_path" ]]; then
  echo "ONNX file not found: $onnx_path" >&2
  exit 1
fi
if [[ -n "$calibration_path" && ! -f "$calibration_path" ]]; then
  echo "Calibration NPZ not found: $calibration_path" >&2
  exit 1
fi
if [[ "$engine_path" != *.engine ]]; then
  echo "Output path must end with .engine: $engine_path" >&2
  exit 2
fi

fp16_path="${engine_path%.engine}.fp16.engine"
int8_path="${engine_path%.engine}.int8.engine"
mkdir -p -- "$(dirname -- "$engine_path")"

echo "Building FP32: $engine_path"
"$trtexec" \
  "--onnx=$onnx_path" \
  "--saveEngine=$engine_path" \
  --noTF32 \
  --buildOnly

echo "Building FP16: $fp16_path"
"$trtexec" \
  "--onnx=$onnx_path" \
  "--saveEngine=$fp16_path" \
  --noTF32 \
  --fp16 \
  --buildOnly

if [[ -n "$calibration_path" ]]; then
  echo "Building calibrated INT8: $int8_path"
  python "$script_dir/build_tensorrt_int8.py" "$onnx_path" "$int8_path" "$calibration_path"
  echo "Calibration data: $calibration_path"
fi

printf 'Done.\nFP32: %s\nFP16: %s\n' "$engine_path" "$fp16_path"
if [[ -n "$calibration_path" ]]; then
  printf 'INT8: %s\n' "$int8_path"
fi
