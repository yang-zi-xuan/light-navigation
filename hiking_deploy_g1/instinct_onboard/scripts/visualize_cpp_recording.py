"""Generate a self-contained offline viewer for a C++ recording."""

import argparse
import base64
import csv
import io
import json
from pathlib import Path

import numpy as np
from PIL import Image
import yaml

from read_cpp_recording import read_recording


def values(array):
    return np.asarray(array, dtype=np.float64).round(5).tolist()


def image_png(array, low, high, invalid_zero=False):
    array = np.asarray(array)
    normalized = np.clip((array - low) / max(high - low, 1e-9), 0, 1)
    stops = np.array([[68, 1, 84], [59, 82, 139], [33, 145, 140], [94, 201, 98], [253, 231, 37]])
    indices = (normalized * 254).astype(np.uint8) + 1
    palette = np.stack([np.interp(np.linspace(0, 1, 255), np.linspace(0, 1, 5), stops[:, c]) for c in range(3)], axis=-1)
    if invalid_zero:
        indices[array == 0] = 0
    buffer = io.BytesIO()
    image = Image.fromarray(indices, mode="P")
    image.putpalette(np.concatenate([np.array([[30, 30, 30]]), palette]).astype(np.uint8).reshape(-1).tolist())
    image.save(buffer, format="PNG")
    return base64.b64encode(buffer.getvalue()).decode("ascii")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--policy", default="d435_student", choices=["d435_student", "lsio", "lsio_unitree", "d435_unitree"])
    parser.add_argument("--image-fps", type=float, default=10, help="Depth-image sampling rate; numeric curves retain every call")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.image_fps <= 0:
        parser.error("--image-fps must be positive")
    directory = args.directory
    metadata = yaml.safe_load((directory / "metadata.yaml").read_text())
    policy = next(p for p in metadata["policies"] if p["name"] == args.policy)
    deploy = yaml.safe_load((directory / policy["config_snapshot"]).read_text())
    config = yaml.safe_load((directory / "config.yaml").read_text())
    joints = deploy["joints"]
    node_indices = [joints["node_order"].index(name) for name in joints["policy_order"]]
    motor_indices = [joints["node_to_motor"][i] for i in node_indices]
    signs = np.array([joints["node_to_motor_sign"][i] for i in node_indices])
    camera = dict(deploy.get("camera", {}))
    camera.update(config["policies"][args.policy].get("depth", {}))
    divisor = camera.get("norm_divisor", camera.get("max_depth_m", 5.0))
    depth_high = camera.get("max_depth_m", divisor)
    timeline = {key: [] for key in ["time", "total", "inference", "depth_age", "state_age", "active", "phase"]}
    network = {key: [] for key in ["time", "cycle", "inference", "actions", "proprio", "target", "sent", "velocity", "height_map"]}
    images = []
    torque = {key: [] for key in ("requested_tau", "command_tau", "tau_est")}
    torque_log = directory / "torque_clipping.csv"
    clipped = {}
    if metadata["format_version"] == 1 and torque_log.exists():
        with torque_log.open() as stream:
            for item in csv.DictReader(stream):
                key = (int(item["command_index"]), int(item["time_ns"]))
                clipped.setdefault(key, []).append(item)
    first_time = None
    previous_cycle = None
    missing = 0
    next_image = -1.0
    height_min, height_max = float("inf"), -float("inf")
    for _, row in read_recording(directory):
        if first_time is None:
            first_time = row["start_monotonic_s"]
        t = row["start_monotonic_s"] - first_time
        if previous_cycle is not None:
            missing += max(0, row["cycle"] - previous_cycle - 1)
        previous_cycle = row["cycle"]
        for key, val in [("time", t), ("total", row["total_ms"]), ("inference", row["combined_inference_ms"]),
                         ("depth_age", row["depth_age_ms"]), ("state_age", row["state_age_ms"]),
                         ("active", row["active_policy"]), ("phase", row["phase"])]:
            timeline[key].append(round(float(val), 5))
        if metadata["format_version"] >= 2:
            for key in torque:
                torque[key].append(values(row[key][node_indices]))
        else:
            current = {key: [None] * 29 for key in torque}
            for item in clipped.get((row["command_index"], row["publish_unix_ns"]), []):
                joint = joints["policy_order"].index(item["joint"])
                for key, column in (("requested_tau", "command_tau_before_nm"),
                                    ("command_tau", "command_tau_after_nm"), ("tau_est", "tau_est_nm")):
                    current[key][joint] = round(float(item[column]), 5)
            for key in torque:
                torque[key].append(current[key])
        for call in row["calls"]:
            if call["policy"] != args.policy:
                continue
            actor = call["engines"]["actor"]
            for key, val in [("time", round(t, 5)), ("cycle", row["cycle"]), ("inference", round(call["inference_ms"], 5)),
                             ("actions", values(actor["actions"].reshape(-1))),
                             ("proprio", values(actor["proprio_history"].reshape(-1)[-96:])),
                             ("target", values(row["target_q"][node_indices])),
                             ("sent", values(row["sent_motor_q"][motor_indices] * signs))]:
                network[key].append(val)
            if "velocity" in actor:
                network["velocity"].append(values(actor["velocity"].reshape(-1)))
            if "height_map" in actor:
                height = -actor["height_map"].reshape(-1) - 0.5
                network["height_map"].append(values(height))
                height_min = min(height_min, float(np.min(height)))
                height_max = max(height_max, float(np.max(height)))
            if t >= next_image and "depth_history" in actor:
                depth = actor["depth_history"][0] * divisor
                mosaic = np.concatenate(list(depth), axis=1)
                item = {"time": round(t, 5), "cycle": row["cycle"], "depth": image_png(mosaic, 0, depth_high, True),
                        "width": mosaic.shape[1], "height": mosaic.shape[0]}
                images.append(item)
                next_image = t + 1 / args.image_fps
    if not network["time"]:
        raise ValueError(f"No calls recorded for {args.policy}")
    data = {
        "name": directory.name, "policy": args.policy, "joint_names": joints["policy_order"],
        "policy_names": [p["name"] for p in metadata["policies"]], "hz": metadata["control_frequency_hz"],
        "missing": missing, "timeline": timeline, "network": network, "images": images,
        "torque": torque,
        "torque_source": "recording" if metadata["format_version"] >= 2 else ("clipping_log" if clipped else "absent"),
        "image_fps": args.image_fps, "depth_max": depth_high,
        "height_range": [height_min, height_max] if network["height_map"] else None,
        "height_grid": {"rows": 16, "columns": 32, "spacing": 0.05, "center_x": 0.3},
        "debug": bool(network["velocity"]), "stride": camera.get("stride", 3),
        "capture_hz": config["camera"]["stream_fps"],
    }
    template = Path(__file__).with_name("cpp_recording_viewer.html").read_text(encoding="utf-8")
    output = args.output or directory / f"visualization_{args.policy}.html"
    output.write_text(template.replace("__RECORDING_DATA__", json.dumps(data, ensure_ascii=False, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")), encoding="utf-8")
    print(f"Saved {output.resolve()}")
    print(f"cycles={len(timeline['time'])} calls={len(network['time'])} images={len(images)} missing_cycles={missing}")


if __name__ == "__main__":
    main()
