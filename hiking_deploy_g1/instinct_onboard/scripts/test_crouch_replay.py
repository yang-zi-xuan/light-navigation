"""Offline crouch comparison: Python/ONNX, Python/TensorRT and C++ replay."""
import json
import subprocess
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import onnxruntime as ort
import yaml

from instinct_onboard.agents.leggedlab_agent import LeggedLabAgent
from instinct_onboard.crouch import CrouchPosture
from instinct_onboard.policy_config import load_policy_config


def main():
    root = Path(__file__).resolve().parents[2]
    output = root / ".d435_validation/crouch"
    output.mkdir(exist_ok=True)
    policy = load_policy_config(root / "instinct_onboard/configs/g1_four_policies.yaml")["policies"]["crouch"]
    manifest = yaml.safe_load((root / policy["path"] / "deploy.yaml").read_text())
    node = SimpleNamespace(
        sim_joint_names=manifest["joints"]["node_order"],
        get_imu_observation=lambda source: ([1, 0, 0, 0], [0.1, -0.2, 0.05], 0),
        project_gravity=lambda quat: np.array([0, 0, -1], np.float32),
        state_age_s=lambda: 0,
    )
    options = ort.SessionOptions()
    options.intra_op_num_threads = 2
    agents = [LeggedLabAgent(
        str(root / policy["path"]), node, model_path=str(root / policy["model_path"]),
        engine_path=str(root / policy["engine_path"]), backend=backend,
        providers=["CPUExecutionProvider"], session_options=options,
    ) for backend in ("onnxruntime", "tensorrt")]
    rng = np.random.RandomState(42)
    fixture = {"frames": [], "steps": []}
    expected = []
    errors = {"python_trt_action": 0.0}
    postures = ([0, 0], [0.5, 0.9375], [1, 0], [0.5, -0.9375])
    for tick in range(24):
        node.joint_pos_ = (agents[0].default_joint_pos + rng.normal(0, 0.08, 29)).astype(np.float32)
        node.joint_vel_ = rng.normal(0, 0.2, 29).astype(np.float32)
        nominal = (agents[0].default_joint_pos + rng.normal(0, 0.1, 29)).astype(np.float32)
        command = rng.uniform(-0.3, 0.3, 3).astype(np.float32)
        posture = postures[tick % len(postures)]
        exclusive = tick % 3 == 0
        for agent in agents:
            agent.posture_command[0] = posture
            agent.update_observation(tick, command, nominal, exclusive)
            target = agent.infer()
            if agent is agents[0]:
                raw = agent._pending_raw_action.copy()
                expected.append({"obs": agent._history.ravel().copy(), "raw": raw,
                                 "target": target.position, "kp": target.kp, "kd": target.kd})
            else:
                error = float(np.max(np.abs(raw - agent._pending_raw_action)))
                errors["python_trt_action"] = max(errors["python_trt_action"], error)
                np.testing.assert_allclose(agent._pending_raw_action, raw, atol=1e-4, rtol=1e-4)
            agent.commit_output(exclusive)
        fixture["steps"].append({
            "policy": "crouch", "q": node.joint_pos_.tolist(), "dq": node.joint_vel_.tolist(),
            "pelvis": [1, 0, 0, 0], "torso": [1, 0, 0, 0],
            "pelvis_gyro": [0.1, -0.2, 0.05], "torso_gyro": [0, 0, 0],
            "command": command.tolist(), "nominal": nominal.tolist(),
            "exclusive": exclusive, "posture_command": posture,
        })
    fixture_path = output / "fixture.json"
    fixture_path.write_text(json.dumps(fixture))
    result_path = output / "result.yaml"
    subprocess.run([str(root / "instinct_onboard/cpp/build/g1_four_policies"),
                    "--root", str(root), "--replay", str(fixture_path), "--output", str(result_path)], check=True)
    actual = yaml.safe_load(result_path.read_text())
    assert len(actual) == len(expected)
    for reference, result in zip(expected, actual):
        for key, values in reference.items():
            errors[key] = max(errors.get(key, 0), float(np.max(np.abs(values - result[key]))))
            np.testing.assert_allclose(result[key], values, atol=1e-4, rtol=1e-4)

    # Compare both runtimes to the training smoothstep curve, including a queued exit.
    source = output / "posture.cpp"
    source.write_text('''#include "crouch.hpp"
#include <iostream>
int main(){CrouchPosture p(1.6);for(int i=0;i<240;++i){auto c=p.step(i<40,.02);
std::cout<<c[0]<<" "<<c[1]<<"\\n";}}''')
    binary = output / "posture"
    subprocess.run(["g++", "-std=c++17", "-I", str(root / "instinct_onboard/cpp"),
                    str(source), "-o", str(binary)], check=True)
    cpp_posture = np.fromstring(subprocess.check_output([str(binary)]).decode(), sep=" ").reshape(-1, 2)
    ramp = CrouchPosture(1.6)
    python_posture = np.asarray([ramp.step(i < 40, .02) for i in range(240)])
    t = np.arange(1, 241) * .02
    down = np.clip(t / 1.6, 0, 1)
    up = np.clip((t - 1.6) / 1.6, 0, 1)
    training = np.column_stack((down**2 * (3-2*down) - up**2 * (3-2*up),
                                (6*down*(1-down) - 6*up*(1-up)) / 1.6))
    np.testing.assert_allclose(python_posture, training, atol=1e-6)
    np.testing.assert_allclose(cpp_posture, training, atol=1e-6)
    assert ramp.upright
    report = {"replay_steps": len(actual), "posture_steps": len(training), "max_abs_error": errors}
    (output / "comparison.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
    agents[1].session.close()


if __name__ == "__main__":
    main()
