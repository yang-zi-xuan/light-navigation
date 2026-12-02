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

The shadow plant advances the floating-base G1 with gravity, two-foot contact
and torque-limited PD actuation in MuJoCo. The hand point is fixed to each
wrist yaw link. The encoder consumes two palm poses and a head reference. The
decoder produces 29 motor targets. See the [operator example](../WORKSPACE_STARTUP.md#用-sonic-planner-预演手掌目标).
Simulation receipts identify synthetic feedback and motor output as disabled.

### Stationary hardware control

On G1 #15, release the previous motor owner, then run the following command.

```bash
G1_SONIC_BACKEND=tensorrt bash /home/unitree/astra-navigation/lidar_navigation/scripts/fusion_control.sh start --controller sonic --actuate
```

The launcher selects the installed `inspire_dfq` hand by default. Release all
handheld buttons and center the sticks. To skip the synthetic startup test of
the first plan, palm tracking and release, append `--no-dry-run` to the
hardware command above. The models still load, and the controller checks
motor ownership before entering `passive`.
Wait for `State: passive`. Press
`Start` to enter fixed pose. After about two seconds in fixed pose, press
`L1 + D-pad Right` to enter `sonic_planner`. Press `F1` for damping.

With the built-in settings, one hand at a time can move within 0.05 m of its
initial standing palm, at up to 0.04 m/s and through up to 0.10 rad. These
are software limits. The launcher checks the installed geometry before
taking over navigation.

### Optional measured standing envelope

To select limits measured on site, set `G1_SONIC_QUALIFICATION` to the path of
the record from supervised standing trials with the installed equipment. The
launcher validates an explicitly selected record against the robot, installed
files and selected inference backend. The record has the following fields.

| Field | Measured value or identifier |
| --- | --- |
| `scope`, `robot_serial`, `end_effector`, `backend` | `stationary_sonic_palm`, device-tree serial without the terminating NUL, installed hand profile and inference backend |
| `sha256` | Object mapping `executable`, `hand_geometry`, `kinematics`, `sonic.json`, `planner.json`, `fixedpose.json` and `passive.json` to the SHA-256 of the tested files. Hand geometry is the installed `g1_arm_model.json`. Kinematics is the XML referenced by `planner.json`. |
| `verified` | Confirmed field results for `exclusive_motor_owner`, `stationary_sweep`, `handheld_takeover` and `damping_stop` (booleans). Include all permitted hand poses, speeds and installed equipment in the sweep. |
| `palm_radius_m`, `palm_speed_m_s`, `palm_rotation_rad` | Tested radius around each initially measured standing palm, speed and angular excursion. Software ceilings are 0.15 m, 0.10 m/s and 0.5 rad. |
| `position_tolerance_m`, `orientation_tolerance_rad`, `control_cycle_p99_ms` | Demonstrated tracking tolerances and measured 99th-percentile cycle duration under concurrent load. The control period is 20 ms. |
| `simultaneous_hands` | Defaults to false. Enable only after qualifying both arms moving together. |

The integrated path watches publication discovery on `rt/lowcmd` and stops
sending on a detected competing writer. DDS discovery is asynchronous. Physical
control ownership and workspace clearance still require onsite confirmation.
The stationary profile rejects walking velocities, requires fresh standing
odometry for hand commands, and checks waist and arm samples between feedback
and proposed commands against the installed joint and body geometry. `F1`
retains the independent damping path. Hardware walking with a hand target
requires a separate combined-motion validation.
