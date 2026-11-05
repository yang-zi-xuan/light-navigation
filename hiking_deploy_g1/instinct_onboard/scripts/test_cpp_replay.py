"""Compare C++ observations, TensorRT actions and motor mapping to Python/ORT FP32.

Offline only: this test does not create robot subscriptions or motor publishers.
"""
import argparse
import json
import subprocess
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import onnxruntime as ort
import rclpy
import yaml
from instinct_onboard.agents.leggedlab_agent import LeggedLabAgent
from instinct_onboard.agents.parkour_agent import ParkourAgent, ParkourStandAgent
from instinct_onboard.ros_nodes.depth_history import DepthFrame, DepthFrameHistory
from instinct_onboard.ros_nodes.unitree import UnitreeNode
from instinct_onboard.target_joint_state import TargetJointState


def load_reference_models(self):
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    options.inter_op_num_threads = 1
    for key, name in (("depth_encoder", "0-depth_encoder.onnx"), ("actor", "actor.onnx")):
        self.ort_sessions[key] = ort.InferenceSession(
            str(Path(self.logdir) / "exported" / name), sess_options=options, providers=["CPUExecutionProvider"]
        )


class ReferenceParkour(ParkourAgent):
    _load_models = load_reference_models


class ReferenceStand(ParkourStandAgent):
    _load_models = load_reference_models


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=Path(".d435_validation/cpp"))
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    args.output.mkdir(parents=True, exist_ok=True)
    cfg = yaml.safe_load((root / "instinct_onboard/configs/g1_four_policies.yaml").read_text())
    rclpy.init()
    node = UnitreeNode(robot_class_name=cfg["robot"]["class_name"], dryrun=True)
    node.depth_resolution = tuple(cfg["camera"]["hiking_size"])
    node.depth_fps = cfg["camera"]["capture_frequency_hz"]
    node.base_velocity_cmd = np.zeros(3, np.float32)
    node.refresh_camera_data = lambda: None
    depth_cfg = cfg["policies"]["d435_student"]["depth"]
    history = DepthFrameHistory(capacity=120, preprocess_options=depth_cfg)
    parkour = ReferenceParkour(
        str(root / cfg["policies"]["hiking_parkour"]["path"]), node, depth_vis=False, pointcloud_vis=False
    )
    agents = {
        "hiking_stand": ReferenceStand(str(root / cfg["policies"]["hiking_stand"]["path"]), node),
        "hiking_parkour": parkour,
    }
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    options.inter_op_num_threads = 1
    for name in ("lsio", "d435_student"):
        p = cfg["policies"][name]
        agents[name] = LeggedLabAgent(
            str(root / p["path"]),
            node,
            depth_history=history,
            providers=["CPUExecutionProvider"],
            session_options=options,
            model_path=str(root / p["model_path"]),
            depth_config=p.get("depth"),
            depth_capture_frequency_hz=cfg["camera"]["stream_fps"],
        )
    rng = np.random.RandomState(42)
    fixture = {"frames": [], "steps": []}
    # Values exercise invalid, near/far clipping, resize, inpaint and normalization.
    for i in range(10):
        image = rng.uniform(0, 5, (72, 128)).astype(np.float32)
        image[::7, ::5] = 0
        frame = DepthFrame(i, time.time_ns(), time.monotonic_ns(), image, "unix_time")
        history.append(frame)
        fixture["frames"].append({"id": i, "width": 128, "height": 72, "metres": image.ravel().tolist()})
    node.hiking_depth_frame = parkour.preprocess_depth_frame(
        cv2.resize(image, node.depth_resolution, interpolation=cv2.INTER_NEAREST)
    )
    expected = []
    for tick in range(24):
        for name, agent in agents.items():
            node.joint_pos_ = (parkour.default_joint_pos + rng.normal(0, 0.08, 29)).astype(np.float32)
            node.joint_vel_ = rng.normal(0, 0.2, 29).astype(np.float32)
            pelvis = rng.normal(size=4).astype(np.float32)
            torso = rng.normal(size=4).astype(np.float32)
            pelvis /= np.linalg.norm(pelvis)
            torso /= np.linalg.norm(torso)
            pg = rng.normal(0, 0.2, 3).astype(np.float32)
            tg = rng.normal(0, 0.2, 3).astype(np.float32)
            node.low_state_buffer = SimpleNamespace(imu_state=SimpleNamespace(quaternion=pelvis, gyroscope=pg))
            node.torso_imu_buffer = SimpleNamespace(quaternion=torso, gyroscope=tg)
            node.low_state_arrival_time_ns = time.monotonic_ns()
            node.pelvis_imu_arrival_time_ns = node.low_state_arrival_time_ns
            node.torso_imu_arrival_time_ns = node.low_state_arrival_time_ns
            now = time.time_ns()
            # Preserve evenly-spaced, newest-to-oldest capture semantics throughout this offline test.
            for index, frame in enumerate(history._frames):
                object.__setattr__(
                    frame, "capture_time_ns", now - round((9 - index) / cfg["camera"]["stream_fps"] * 1e9)
                )
            command = rng.uniform(-0.5, 0.5, 3).astype(np.float32)
            node.base_velocity_cmd = command
            nominal = (parkour.default_joint_pos + rng.normal(0, 0.1, 29)).astype(np.float32)
            node.last_sent_target_joint_state = TargetJointState(
                nominal, np.zeros(29, np.float32), np.zeros(29, np.float32), parkour.p_gains, parkour.d_gains
            )
            exclusive = tick % 3 == 0
            reset = name.startswith("hiking") and tick == 12
            if reset:
                agent.reset()
            step = {
                "policy": name,
                "q": node.joint_pos_.tolist(),
                "dq": node.joint_vel_.tolist(),
                "pelvis": pelvis.tolist(),
                "torso": torso.tolist(),
                "pelvis_gyro": pg.tolist(),
                "torso_gyro": tg.tolist(),
                "command": command.tolist(),
                "nominal": nominal.tolist(),
                "exclusive": exclusive,
                "reset": reset,
            }
            fixture["steps"].append(step)
            agent.update_observation(tick, command=command, q_nominal_node=nominal, exclusive_control=exclusive)
            target = agent.infer()
            if isinstance(agent, LeggedLabAgent):
                obs = agent._history.ravel().copy()
                raw = agent._pending_raw_action.copy()
                dep = (
                    np.stack([f.processed_depth for f in history.sample()]).ravel()
                    if name == "d435_student"
                    else np.empty(0, np.float32)
                )
                agent.commit_output(exclusive)
            else:
                obs = agent._cached_proprio_obs.ravel().copy()
                dep = agent._cached_depth_obs.ravel().copy()
                raw = (target.position - agent.default_joint_pos) / agent.action_terms[0].scale
            kp = np.clip(target.kp, 0, 500)
            kd = np.clip(target.kd, 0, 20)
            clipped = node.clip_by_torque_limit(target.position, kp, kd)
            motors = np.zeros(29, np.float32)
            motors[node.joint_map] = clipped * node.joint_signs
            expected.append(
                {
                    "obs": obs,
                    "depth": dep,
                    "raw": raw,
                    "target": target.position,
                    "kp": target.kp,
                    "kd": target.kd,
                    "motor": motors,
                }
            )
    fixture_path = args.output / "fixture.json"
    fixture_path.write_text(json.dumps(fixture, separators=(",", ":")))
    result_path = args.output / "result.yaml"
    subprocess.run(
        [
            str(root / "instinct_onboard/cpp/build/g1_four_policies"),
            "--root",
            str(root),
            "--replay",
            str(fixture_path),
            "--output",
            str(result_path),
        ],
        check=True,
    )
    actual = yaml.load(result_path.read_text(), Loader=yaml.CSafeLoader)
    errors = {name: {} for name in agents}
    failures = []
    for i, (ref, got) in enumerate(zip(expected, actual)):
        name = fixture["steps"][i]["policy"]
        for key, arr in ref.items():
            val = np.asarray(got[key] or [], np.float32)
            maximum = float(np.max(np.abs(arr - val))) if arr.size else 0.0
            errors[name][key] = max(errors[name].get(key, 0), maximum)
            if not np.allclose(arr, val, rtol=1e-4, atol=1e-4):
                failures.append((i, name, key, maximum))
    report = {"steps": len(actual), "max_abs_error": errors, "failures": failures}
    (args.output / "comparison.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    assert len(actual) == len(expected) and not failures, "C++ replay differs from Python FP32 reference"


if __name__ == "__main__":
    main()
