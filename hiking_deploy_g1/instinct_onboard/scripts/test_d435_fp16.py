"""Offline FP32/FP16 comparison on captured D435 policy inputs; no robot I/O."""

import argparse
import json
import time
from pathlib import Path

import numpy as np
import yaml
from instinct_onboard.agents.tensorrt_session import TensorRTSession


def stats(values):
    values = np.asarray(values)
    return dict(
        n=int(values.size), mean=float(values.mean()), p95=float(np.percentile(values, 95)), max=float(values.max())
    )


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inputs", type=Path, default=root / ".d435_validation/precision.inputs.npz")
    parser.add_argument("--report", type=Path, default=root / ".d435_validation/fp16_comparison.json")
    args = parser.parse_args()
    config = yaml.safe_load((root / "instinct_onboard/configs/g1_four_policies.yaml").read_text())
    policy = config["policies"]["d435_student"]
    model = root / policy["model_path"]
    bundle = yaml.safe_load((root / policy["path"] / "deploy.yaml").read_text())
    scale = np.asarray(bundle["action"]["scale"], np.float32)
    default = np.asarray(bundle["joints"]["default_pos"], np.float32)
    clip = bundle["action"]["clip"]
    paths = {"fp32": model.with_suffix(".engine"), "fp16": model.with_suffix(".fp16.engine")}
    sessions = {}
    try:
        sessions = {name: TensorRTSession(path) for name, path in paths.items()}
        data = np.load(args.inputs)
        names = [binding.name for binding in sessions["fp32"].get_inputs()]
        samples = [{name: data[name][i] for name in names} for i in range(len(data[names[0]]))]
        for name, session in sessions.items():
            assert {v.name: tuple(v.shape) for v in session.get_inputs()} == {k: v.shape for k, v in samples[0].items()}
            for i in range(50):
                session.run(None, samples[i % len(samples)])
        durations = {name: [] for name in sessions}
        # ABBA order limits warmup/clock drift; both engines see the same 512 inputs.
        for name in ("fp32", "fp16", "fp16", "fp32"):
            session = sessions[name]
            for i in range(256):
                started = time.perf_counter()
                result = session.run(None, samples[i % len(samples)])[0]
                durations[name].append((time.perf_counter() - started) * 1000)
                assert np.isfinite(result).all(), f"{name} returned NaN/Inf"
        outputs = {
            name: np.stack([session.run(None, sample)[0] for sample in samples]) for name, session in sessions.items()
        }
        actions = np.abs(outputs["fp16"] - outputs["fp32"])
        targets = {name: default + scale * np.clip(output, -clip, clip) for name, output in outputs.items()}
        joint_error = np.abs(targets["fp16"] - targets["fp32"])
        report = {
            "captured_input_file": str(args.inputs),
            "distinct_samples": len(samples),
            "engines": {k: str(v) for k, v in paths.items()},
            "io_dtype": "float32",
            "inference_ms": {name: stats(values) for name, values in durations.items()},
            "raw_action_abs_error": stats(actions),
            "joint_target_abs_error_rad": stats(joint_error),
            "max_joint_target_error_deg": float(np.rad2deg(joint_error.max())),
            "all_finite": bool(all(np.isfinite(v).all() for v in outputs.values())),
        }
        report["speedup"] = report["inference_ms"]["fp32"]["mean"] / report["inference_ms"]["fp16"]["mean"]
        args.report.write_text(json.dumps(report, indent=2) + "\n")
        print(json.dumps(report, indent=2), flush=True)
        assert report["all_finite"]
        # Separate candidate configuration; the normal entry continues to use FP32.
        policy["engine_path"] = str(paths["fp16"])
        candidate = args.report.parent / "g1_four_policies_fp16.yaml"
        candidate.write_text(yaml.safe_dump(config, sort_keys=False))
        print("Candidate config:", candidate, flush=True)
    finally:
        for session in sessions.values():
            session.close()


if __name__ == "__main__":
    main()
