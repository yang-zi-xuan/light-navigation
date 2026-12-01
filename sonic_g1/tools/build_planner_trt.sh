#!/usr/bin/env bash
set -euo pipefail

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
build_dir="${1:-$root/build}"
python="${PYTHON:-python3}"
trtexec="${TRTEXEC:-/usr/src/tensorrt/bin/trtexec}"
model="$root/models/planner_sonic.onnx"
work="$build_dir/planner_trt"
test -x "$build_dir/planner_engine_check" || { echo "Build with -DRM_TENSORRT=ON first"; exit 1; }
test -x "$trtexec" || { echo "Set TRTEXEC to the TensorRT 8 trtexec binary"; exit 1; }
mkdir -p "$work"
"$python" "$root/tools/planner_trt_onnx.py" "$model" "$work/planner_sonic_trt.onnx"
"$trtexec" --onnx="$work/planner_sonic_trt.onnx" --saveEngine="$work/planner_sonic_fp32.plan" \
  --workspace=2048 --buildOnly --noTF32 > "$work/trtexec.log" 2>&1 || { tail -30 "$work/trtexec.log"; exit 1; }
"$build_dir/planner_engine_check" --onnx "$model" --engine "$work/planner_sonic_fp32.plan" \
  --transformed "$work/planner_sonic_trt.onnx"
install -m 644 "$work/planner_sonic_fp32.plan" "$work/planner_sonic_fp32.plan.json" "$root/models/"
echo 'Verified. Add "planner_engine": "../models/planner_sonic_fp32.plan" to config/planner.json to enable.'
