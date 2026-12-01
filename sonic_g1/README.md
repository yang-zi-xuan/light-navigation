# G1 SONIC controller

The G1 navigation profile uses the NVIDIA GEAR SONIC G1/29 planner, encoder and
decoder. ASTRA passes body-frame SI velocities and independent pelvis-frame
`sonic_palm` hand targets to the same process. The outlet reports the feedback
source separately from the requested target.

## Build and verify

Build in Linux on the target architecture. Provide matching ONNX Runtime and
MuJoCo C++ headers and libraries. Unitree SDK2 may be installed as a CMake
package or provided through `UNITREE_SDK2_ROOT`. CMake also needs Eigen,
nlohmann JSON, OpenSSL and Cyclone DDS. Set `RM_TENSORRT=ON` to build with
the supported TensorRT 8 backend.
The stock TensorRT profile keeps the kinematic planner on CPU. To evaluate
a GPU planner on the target machine, build with `RM_TENSORRT=ON` and run
`bash sonic_g1/tools/build_planner_trt.sh` with NumPy, ONNX and ONNX Runtime
in the Python environment. Enable the generated engine in `planner.json`
only after the CPU-versus-TensorRT comparison succeeds.

Keep the original SONIC model files in `sonic_g1/models/`. They are excluded
from Git. Use the existing hashes in `MODEL_SHA256SUMS` and the provenance
checks in the runtime. The model terms are in `licenses/`.

```bash
cmake -S sonic_g1 -B sonic_g1/build \
  -DONNXRUNTIME_ROOT="$ONNXRUNTIME_ROOT" -DMUJOCO_ROOT="$MUJOCO_ROOT" \
  -DUNITREE_SDK2_ROOT="$UNITREE_SDK2_ROOT"
cmake --build sonic_g1/build -j2
(cd sonic_g1/build && ctest --output-on-failure)
```

The build for ASTRA navigation must regenerate `plan_interfaces` and rebuild
its dependents, including `navigation_bridge` and `mpc_tracking`, together.
Use the repository's ordinary navigation build entry.

## Controller profiles

`fusion_control.sh start --controller sonic --no-actuate` launches the
navigation-to-SONIC adapter and a model-inference process with synthetic joint
feedback and no DDS motor output. Use `G1_SONIC_BACKEND=tensorrt` to select
TensorRT when the matching engines are provisioned. Default fusion startup
continues to select the existing custom controller.

The integrated hardware path rejects startup while exclusive whole-body writer
ownership and simultaneous walking/arm swept clearance remain unqualified.
A successful dry run establishes the software contract with the supplied
models. It does not establish motor tracking, clearance or stopping distance.
