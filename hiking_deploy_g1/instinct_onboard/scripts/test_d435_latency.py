"""Real-sensor D435 benchmark; publishes exclusively to a dry-run topic."""

import argparse
import json
import threading
import time
from collections import defaultdict
from pathlib import Path

import numpy as np
import onnxruntime as ort
import rclpy
import yaml

from g1_multi_policy import DEFAULT_CONFIG, G1MultiPolicyNode
from instinct_onboard.agents.multi_policy import MultiPolicyState
from instinct_onboard.ros_nodes import depth_history as depth_module


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["onnxruntime", "tensorrt"], required=True)
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    with DEFAULT_CONFIG.open() as stream:
        config = yaml.safe_load(stream)
    config["policies"]["d435_student"]["backend"] = args.backend
    config["latency_report_interval_s"] = -1
    rows = defaultdict(list)
    real_inputs = []
    phase = "startup"
    inference_ms = 0.0
    last_frame_id = None
    seen_processed = set()
    background_calls = defaultdict(int)
    node = None
    original_preprocess = depth_module.preprocess_d435_depth
    rclpy.init()

    def spin_until(predicate, timeout_s):
        deadline = time.monotonic() + timeout_s
        while not predicate():
            if time.monotonic() > deadline:
                raise TimeoutError("Timed out waiting for D435")
            rclpy.spin_once(node, timeout_sec=0.05)

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

    def assert_background(function, name):
        def process(*a, **kw):
            assert threading.current_thread() is not threading.main_thread(), name
            background_calls[name] += 1
            return function(*a, **kw)
        return process

    try:
        node = G1MultiPolicyNode(config, nodryrun=False)
        assert node.dryrun and node.low_cmd_topic.startswith("/lowcmd_dryrun_")
        node.joystick.data.ly = node.joystick.data.lx = node.joystick.data.rx = 0.0
        print("dryrun_topic", node.low_cmd_topic, flush=True)
        agent = node.agents["d435_student"]
        depth_module.preprocess_d435_depth = assert_background(original_preprocess, "d435")
        original_tick = node._control_tick

        def tick():
            node.joystick.data.ly = node.joystick.data.lx = node.joystick.data.rx = 0.0
            return original_tick()

        node._control_tick = tick
        original_record = node._record_control_latency

        def record(started):
            if phase in ("transition", "stable"):
                rows[phase + ".control_ms"].append((time.monotonic() - started) * 1000)
            original_record(started)

        node._record_control_latency = record
        original_session = agent.session

        class TimedSession:
            def run(self, outputs, inputs):
                nonlocal inference_ms
                started = time.monotonic()
                result = original_session.run(outputs, inputs)
                inference_ms = (time.monotonic() - started) * 1000
                if phase == "stable" and len(real_inputs) < 64:
                    real_inputs.append(({k: v.copy() for k, v in inputs.items()}, result[0].copy()))
                return result

            def __getattr__(self, name):
                return getattr(original_session, name)

        agent.session = TimedSession()
        original_send = node.send_target_joint_state

        def send(target):
            nonlocal last_frame_id
            sent = original_send(target)
            published = time.time_ns()
            frame = agent.last_depth_frame
            if sent and frame is not None:
                if phase == "stable":
                    assert frame.clock == "unix_time" and frame.processed_depth is not None
                    rows["stable.inference_ms"].append(inference_ms)
                    rows["stable.depth_age_at_read_ms"].append((agent.last_depth_read_time_ns - frame.capture_time_ns) / 1e6)
                    rows["stable.used_capture_to_publish_ms"].append((published - frame.capture_time_ns) / 1e6)
                    if frame.frame_id != last_frame_id:
                        rows["stable.first_use_ms"].append((published - frame.capture_time_ns) / 1e6)
                    if frame.frame_id not in seen_processed:
                        rows["stable.receive_to_processed_ms"].append((frame.processed_time_ns - frame.arrival_time_ns) / 1e6)
                        seen_processed.add(frame.frame_id)
                last_frame_id = frame.frame_id
            return sent

        node.send_target_joint_state = send
        node.start_ros_handlers()
        spin_until(lambda: agent.ready()[0], 15)
        # Dry-run cannot physically finish homing; bypass only in this test process.
        node.cold_start_complete = True
        phase = "transition"
        assert node.controller.request_switch("d435_student")
        spin_until(lambda: node.controller.current_policy == "d435_student" and node.controller.state == MultiPolicyState.ACTIVE, 10)
        phase = "warmup"
        spin_for(2)
        phase = "stable"
        started = time.monotonic()
        spin_for(args.seconds)
        elapsed = time.monotonic() - started
        phase = "done"
        report = {"backend": args.backend, "elapsed_s": elapsed, "background_calls": dict(background_calls)}
        for name, samples in rows.items():
            values = np.asarray(samples)
            report[name] = dict(n=len(values), mean=float(values.mean()), p50=float(np.percentile(values, 50)),
                                p95=float(np.percentile(values, 95)), p99=float(np.percentile(values, 99)), max=float(values.max()))
            if name.endswith("control_ms"):
                report[name]["over_20ms"] = int(np.count_nonzero(values > 20))
        if args.backend == "tensorrt":
            np.savez(args.report.with_suffix(".inputs.npz"),
                     **{name: np.stack([inputs[name] for inputs, _ in real_inputs]) for name in real_inputs[0][0]},
                     actions=np.stack([output for _, output in real_inputs]))
            report["output_comparison"] = {}
            for name, providers in (
                ("current_cuda", ["CUDAExecutionProvider", "CPUExecutionProvider"]),
                ("cuda_fp32", [("CUDAExecutionProvider", {"use_tf32": "0"}), "CPUExecutionProvider"]),
                ("cpu_fp32", ["CPUExecutionProvider"]),
            ):
                reference = ort.InferenceSession(agent.contract.model_path, sess_options=node.session_options,
                                                providers=providers)
                errors, joint_errors, matched = [], [], []
                for inputs, actual in real_inputs:
                    expected = reference.run([agent.contract.output_name], inputs)[0]
                    errors.append(float(np.max(np.abs(actual - expected))))
                    joint_errors.append(float(np.max(np.abs(actual - expected) * agent.contract.action_scale)))
                    matched.append(bool(np.allclose(actual, expected, rtol=1e-4, atol=1e-4)))
                report["output_comparison"][name] = dict(samples=len(errors), allclose=all(matched), max_action_error=max(errors), max_joint_error_rad=max(joint_errors))
        args.report.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2), flush=True)
        if args.backend == "tensorrt":
            assert all(report["output_comparison"][name]["allclose"] for name in ("cuda_fp32", "cpu_fp32")), "TensorRT FP32 output mismatch"
    except Exception:
        if node is not None:
            latest = node.depth_history.latest
            print("depth_diagnostic", {
                "age_ms": (time.time_ns() - latest.capture_time_ns) / 1e6 if latest else None,
                "worker_error": repr(node._camera_worker_error),
                "missing_frames": node.depth_history.missing_frames,
                "capture_ns": [frame.capture_time_ns for frame in node.depth_history.sample()],
            }, flush=True)
        raise
    finally:
        if node is not None:
            node.destroy_node()
        depth_module.preprocess_d435_depth = original_preprocess
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
