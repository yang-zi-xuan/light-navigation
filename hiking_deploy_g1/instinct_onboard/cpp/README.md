# G1 C++ policy controller

This entry uses Unitree SDK2 C++ DDS and TensorRT FP32 for the configured policies.
The Python entry uses the same D435 variant configuration. Do not run both controllers together.

CUDA Graph is enabled by default for C++ TensorRT inference. To disable it for
one run, use `G1_CUDA_GRAPH=0 ./run_d435_cpp.sh`. Engine files do not need rebuilding.

From `~/longan/hiking_deploy_g1`:

```bash
source setup_g1_foxy.sh
python instinct_onboard/scripts/build_tensorrt.py --all
cmake -S instinct_onboard/cpp -B instinct_onboard/cpp/build
cmake --build instinct_onboard/cpp/build -j2
./run_d435_cpp.sh                 # dry-run; isolated command topic, motor mode 0
./run_d435_cpp.sh --nodryrun      # real robot; releases the motion service
```

Entering LSIO or D435 announces the mode through the robot speaker by default,
including automatic LSIO fallback when depth expires. Add `--no-voice` to disable
announcements for that run: `./run_d435_cpp.sh --nodryrun --no-voice`.

Startup waits for START with damping (Kp = 0, Kd = 2). Press START to move from
the measured joint positions to the initial policy's default pose using a
smoothstep trajectory: at least 3 seconds, with target joint speed at most
0.3 rad/s. It then holds that pose with the policy's position and damping gains,
without running policy inference. Press R1 = Hiking stand, X = LSIO,
Y = D435, B = crouch, A = LSIO Unitree, or down = D435 Unitree to begin the selected policy; those buttons are ignored
while waiting for START or returning to the default pose. Holding a button
through the return does not select it afterward; release and press it again.
L2 or R2 stops the controller and publishes motor-off.
Controller states 10/8/11 indicate waiting/returning/holding. The recording's
existing startup phase 0 covers all three stages, with zero inference records.
Hiking stand/parkour switches reset the destination policy immediately; other
switches use the existing 0.6-second blend with zero velocity command.

`lsio_unitree` uses checkpoint 160000 from
`2026-11-01_23-50-55Z_lsio_unitree_v3_impulse30_resume156500_touchdown_impulse30_window200_std020_ent002_5f30804d`.
Its bundle `policies/g1_lsio_unitree_134500/deploy.yaml` contains the training
Kp/Kd, default joint pose and per-joint action scales. It runs at 50 Hz with
20 frames of proprioceptive history. Rebuild its engine with
`./build_tensorrt.sh --policy lsio_unitree`.

`d435_unitree` uses the debug ONNX from checkpoint 98500 in
`2026-11-01_00-52-01Z_student_unitree_gap_forward_lownoise_resume95500_teacher188497_mse5_std025_ent002_381ee3fd`.
It uses Unitree PD, default pose and action scales, 50 proprioceptive frames,
and six 60 Hz depth frames at offsets `[0, 4, 8, 16, 32, 64]`.
Depth older than 0.1 seconds switches it to `lsio_unitree`; fresh depth is
required to enter it. Mode changes use the existing voice announcements.
Build with `./build_tensorrt.sh --policy d435_unitree`.

Crouch first blends in upright, then lowers over 1.6 seconds using the training
smoothstep posture command `[c, dc/dt]`. It holds the low pose until another
policy is requested. X/Y/R1/A/down requests stop travel, finish any lowering ramp,
raise over 1.6 seconds, then blend to the requested policy. L2/R2 remains immediate.
At full crouch, the joystick permits forward travel up to 0.35 m/s and yaw up to
0.2 rad/s; backward and lateral commands are zero. These limits interpolate with
the posture value, matching boxes training. Both Python and C++ entries use this logic.

Configure `policies.crouch.model_path`, `engine_path` and `posture` in
`instinct_onboard/configs/g1_four_policies.yaml`. The supplied model is
`policies/g1_crouch/.../exported/122500/policy_122500.onnx`.

```bash
./build_tensorrt.sh --policy crouch
./build_tensorrt.sh --policy crouch --fp16
```

The builder fixes dynamic ONNX batch dimensions to one in a temporary copy before
building. FP16 writes a separate `.fp16.engine`; set `engine_path` to select it.
Restart the controller after changing model paths.

The C++ entry also loads `fsq_recover` and `fsq_stand2lie` from their top-level
configuration entries. Hold L1, then press X for recovery or up for stand2lie.
Complete FSQ chords take priority over ordinary buttons; release the chord before
requesting another state. R1/X/Y/B/A/down select stand/LSIO/D435/crouch/LSIO Unitree/D435 Unitree, and L2/R2
remain the immediate motor-off stop.

Either FSQ chord interrupts the current policy, a blend, crouch ramp or any startup stage.
Entry clears that FSQ's history and heading alignment and starts its reference
from the beginning. Recovery uses 500 reference frames; stand2lie uses 576, both
at 50 Hz. The first two ticks retain the previous target while aligning heading.
After the reference ends, the policy continues inferring against its final frame
until a button requests a different state. R1/X/Y/B/A/down return directly to the chosen
policy with fresh observation history; B then performs its normal crouch ramp.
The joystick velocity command is zero while an FSQ state is active.

Both FSQ bundles live under `policies/`. Their `deploy.yaml` selects the ONNX,
engine and reference motion paths. Build on the deployment Jetson with:

```bash
./build_tensorrt.sh --policy fsq_recover
./build_tensorrt.sh --policy fsq_stand2lie
```

FSQ preserves the source version's FP32 precision with TF32 disabled. Its builder
rejects `--fp16`. `--record` includes both FSQ engines, their inputs/outputs and
the reference-motion snapshots. These two states are available in the C++ entry.

To archive the entire deployment directory, including weights and Git history,
while excluding `recordings`, run `./backup_zip.sh`. The ZIP is written beside
the project with a timestamp. An optional argument specifies the output ZIP path;
an existing archive is not overwritten.

Edit `instinct_onboard/configs/g1_four_policies.yaml` as before. The C++ entry
always uses TensorRT; ONNX `model_path` selects the sibling `.engine` file.
After changing an ONNX model, run `build_tensorrt.py --all` on this Jetson.
Hiking models are `exported/0-depth_encoder.engine` and `exported/actor.engine`
under each configured policy directory. Restart after editing configuration.

Set `policies.d435_student.variant` to `legacy` or `temporal` in that YAML.
The selected `variants` entry supplies the model/engine paths, camera FPS,
proprio history length and depth sampling parameters to both launchers and the
engine builder. `legacy` uses 30 Hz, 10 proprio frames and depth offsets
`[0, 3, 6, 9]`; `temporal` uses 60 Hz, 50 proprio frames and offsets
`[0, 4, 8, 16, 32, 64]`. Depth is newest-to-oldest; proprio is oldest-to-newest.
Run `./build_tensorrt.sh` to build the selected FP32 engine, or
`./build_tensorrt.sh --fp16` for its separate FP16 engine. To select FP16, edit
`engine_path` inside the selected variant. Restart the launcher after switching.

To build a separate D435 mixed-FP16 engine with FP32 inputs and outputs:

```bash
python instinct_onboard/scripts/build_tensorrt.py --policy d435_student --fp16
```

The default configuration selects FP32. The selected variant's `engine_path`
chooses the engine for both the Python and C++ entries. FP16 should be compared
against the corresponding ONNX model using inputs of that variant's shape.

The selected variant's `stream_fps` overrides `camera.stream_fps` for capture.
Camera reception and both depth
preprocessing paths run outside the control thread. The control loop never waits
for a new capture: D435 uses capture-indexed history, while Hiking samples the
latest processed image into its control-tick history. Only active policies infer;
a blended transition infers its source and destination.

`latency_report_interval_s` sets the reporting interval; `-1` disables timing
collection. Reports are printed by a separate thread. `mean/p95/max` measure the
whole callback, `inference_mean` measures inference, and `depth_age_mean` is the
age of the consumed snapshot, not time spent waiting for depth.

Offline equivalence and live dry-run checks:

```bash
python instinct_onboard/scripts/test_crouch_replay.py
python -m unittest discover -s instinct_onboard/tests -p test_crouch.py
./run_d435_cpp.sh --test-sequence --seconds 60
```

`--test-sequence` bypasses startup wait/return/hold and the joystick readiness wait only in
dry-run, uses zero velocity commands and cycles through stand, LSIO, D435,
crouch, LSIO Unitree and D435 Unitree every six seconds. It cannot be combined with `--nodryrun`.
The ordinary dry-run retains START and the default-pose hold, but sends no motor
commands to the real command topic. `--interface` defaults to the robot-side `eth0`.

The build uses the G1-compatible SDK already present at
`~/pihai/ScaleBFM/ScaleBridge/third_party/unitree_sdk2`; pass
`-DUNITREE_SDK_DIR=/path/to/unitree_sdk2` when configuring on another machine.

FSQ migration verification: 4,384 offline replay steps (recover and stand2lie,
including action feedback, terminal tracking and re-entry) differ from the mixed
version's TensorRT baseline by less than 8e-6. Button-priority/edge/e-stop tests
and the existing crouch/LeggedLab checks pass. As in the source version,
stand2lie has a few ONNX-versus-TensorRT discrepancies near FSQ quantization
boundaries, up to about 0.0029 rad in motor targets. No real motor commands
were sent during these checks.
