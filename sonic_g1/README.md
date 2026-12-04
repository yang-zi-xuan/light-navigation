# G1 SONIC controller

The G1 navigation profile uses the NVIDIA GEAR SONIC G1/29 planner, encoder and
decoder. ASTRA passes body-frame SI velocities and independent pelvis-frame
`sonic_palm` hand targets to the same process. The outlet reports the feedback
source separately from the requested target.

The `stationary_palm_feedback` object in `config/planner.json` enables FK
position correction per hand for stationary, position-only targets. The shipped
profile keeps the experimental correction disabled on both hands. Unspecified sides use the original SONIC
reference. Explicit orientation, translation and turning use the original path.
For each new low-state tick the corrected reference moves towards the measured
position error at the requested speed limit. Each pelvis axis earns additional
reference travel when its measured position progresses in the requested
direction. `position_reference_limited` in the request receipt reports the
reference travel limit. Hardware completion continues to use measured FK.

`stationary_pose_feedback` enables a separate final correction for explicit
position and orientation targets on the configured side. The G1 #15 profile
enables it on the left. After the normal rate-limited approach, the measured
palm must stay within 40 mm and 0.23 rad for 12 fresh 50 Hz samples before
correction begins. The encoder reference moves at up to 50 mm/s within the
requested speed and 0.3 rad/s of angular trim. Each pelvis axis earns further
position trim after its absolute measured error decreases by 1.5 mm. A blocked
axis can accumulate at most 10 mm beyond the last improvement. The corresponding
rotation-vector limits are 0.01 rad of improvement and 0.065 rad of travel.
Total trim is limited to 75 mm and 0.28 rad. If the position or angular error
grows by more than 12 mm or 0.07 rad from entry, the reference slews back to the
original target for the rest of that goal. Walking, release and position-only
requests use their existing control paths. The learned policy retains control
of all joint commands. Hardware arrival still requires independent, fresh joint
FK evidence. Physical contact requires a separate observation.

For explicit pose requests, `feedback.pose_correction_state` reports
`inactive` when this correction path is disabled or inapplicable,
`waiting_for_settle` before it acquires the near pose, `correcting` while
it applies trim, and `withdrawn` after the measured error exceeds its entry
margin. During correction, `position_reference_limited` reports whether the
latest position trim exceeded an axis travel budget or the total trim budget.

The live status for an active request includes `hands[side].tracking_error`.
In the pelvis frame, `goal_minus_policy_fk_m` plus
`policy_fk_minus_measured_m` gives the requested minus measured palm position.
The policy FK uses this tick's finite, reordered output intended for the joint
PD loops. It precedes the independent DDS publication check. When available,
`previous_command` repeats the decomposition against the last confirmed
position-mode DDS write known when this LowState arrived. Its host-side
sequence and age identify the prior sample. A successful write confirms SDK
publication only. The shadow reports its previous applied simulation step.
All vectors include their Euclidean norms and are associated with the sampled
request ID and feedback tick. The outlet's read-only `status` operation accepts
`arm_trace=true` to return the full motor-order arrays, motor feedback,
policy PD gains and encoder reference for the currently sampled request.
Hardware raw torque estimates use N m. Default status omits these trace arrays.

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

### Hardware control

Support G1 #15 on its hoist, release the handheld buttons and center the sticks.
Start the motion controller in its own terminal.

```bash
G1_SONIC_BACKEND=tensorrt bash /home/unitree/astra-navigation/lidar_navigation/scripts/fusion_control.sh start --controller sonic --actuate
```

The launcher selects the installed `inspire_dfq` hand. An explicit hardware
start requests release of the official motion service and verifies the handoff.
Append `--no-dry-run` to skip the synthetic test of the first plan, palm
tracking and release. The controller still loads its models.
At `State: passive`, press and release `Start`. During `preparing`, SONIC
uses the custom controller's timed return to its `hiking_stand` pose, with the
same joint gains and torque limits. When the interpolation ends, it holds
the reference and displays `State: ready`. Confirm the robot has reached
the posture, then press `L1 + D-pad Left` to enter
`sonic_planner`. If you held the combination early, release it and press it
again. Press `F1` for damping.

Run radar localization in a separate terminal for navigation and odometry-based moves.

```bash
bash /home/unitree/astra-navigation/lidar_navigation/scripts/sonic_radar.sh
```

The sticks control walking and turning. Center them for 0.5 seconds and press
`L1 + Y` to toggle the left palm preset. Each hand can receive its own
`sonic_palm` target through the navigation tools while walking. A physical stick
input takes over from software commands. After centering the sticks for at
least 0.5 seconds, press `L1 + D-pad Right` to return control to the tools.

The controller uses the desktop SONIC policy's 29 position targets for joint
PD control. Keep one active motor controller on `rt/lowcmd` at a time.
