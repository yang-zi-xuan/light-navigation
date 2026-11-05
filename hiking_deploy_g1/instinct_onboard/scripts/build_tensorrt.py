"""Build FP32 or mixed-FP16 engines on the deployment Jetson."""

import argparse
import subprocess
import tempfile
from pathlib import Path

import onnx
import yaml
from instinct_onboard.policy_config import load_policy_config


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=root / "instinct_onboard/configs/g1_four_policies.yaml")
    parser.add_argument("--policy", default="d435_student")
    parser.add_argument("--all", action="store_true", help="Build all configured policies, including Hiking encoders")
    parser.add_argument("--fp16", action="store_true", help="Save a separate .fp16.engine with FP32 inputs/outputs")
    args = parser.parse_args()
    config = load_policy_config(args.config)
    policies = dict(config["policies"])
    for name in ("fsq_recover", "fsq_stand2lie"):
        if name in config:
            policies[name] = {**config[name], "type": "fsq"}
    selected = list(policies.values()) if args.all else [policies[args.policy]]
    if args.fp16 and any(p["type"] == "fsq" for p in selected):
        parser.error("FSQ policies require FP32 with TF32 disabled")
    models = []
    for policy in selected:
        if policy["type"] == "fsq":
            bundle = root / policy["path"]
            manifest = yaml.safe_load((bundle / "deploy.yaml").read_text())
            models.append((bundle / manifest["model"], bundle / manifest["engine"]))
        elif policy["type"].startswith("hiking_"):
            for name in ("0-depth_encoder.onnx", "actor.onnx"):
                model = root / policy["path"] / "exported" / name
                models.append((model, model.with_suffix(".engine")))
        else:
            if policy.get("model_path"):
                model = root / policy["model_path"]
            elif policy.get("engine_path"):
                model = (root / policy["engine_path"]).with_suffix(".onnx")
                if model.stem.endswith(".fp16"):
                    model = model.with_name(model.stem[:-5] + ".onnx")
            else:
                bundle = root / policy["path"]
                manifest = yaml.safe_load((bundle / "deploy.yaml").read_text())
                model = bundle / manifest["model"]["file"]
            if model.suffix == ".engine":
                model = model.with_suffix(".onnx")
            engine = root / policy["engine_path"] if policy.get("engine_path") else model.with_suffix(".engine")
            models.append((model, engine))
    for model, engine in models:
        model = model.resolve()
        if args.fp16 and not engine.name.endswith(".fp16.engine"):
            engine = engine.with_suffix(".fp16.engine")
        engine.parent.mkdir(parents=True, exist_ok=True)
        if engine.exists() and engine.stat().st_mtime >= model.stat().st_mtime:
            print(f"Already built: {engine}", flush=True)
            continue
        graph = onnx.load(str(model))
        dynamic_batch = any(not item.type.tensor_type.shape.dim[0].dim_value for item in graph.graph.input)
        with tempfile.TemporaryDirectory(prefix="trt_batch1_", dir=engine.parent) as temporary:
            build_model = model
            if dynamic_batch:
                for item in list(graph.graph.input) + list(graph.graph.output):
                    item.type.tensor_type.shape.dim[0].dim_value = 1
                build_model = Path(temporary) / model.name
                onnx.save(graph, str(build_model))
            subprocess.run(
                [
                    "/usr/src/tensorrt/bin/trtexec",
                    f"--onnx={build_model}",
                    f"--saveEngine={engine}",
                    "--noTF32",
                    "--buildOnly",
                ]
                + (["--fp16"] if args.fp16 else []),
                check=True,
            )


if __name__ == "__main__":
    main()
