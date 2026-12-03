"""Replay verified scene22 registered scans through the production task estimator.

Usage: py src/g1_spatial_memory/test/replay_task_marks.py CAPTURES OUTPUT.json
This is offline, uses a temporary mark store, and makes no robot connection.
"""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import time

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src/g1_spatial_memory/scripts"))
from task_marks import TaskMarks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    spec = json.loads((ROOT / "docs/local_spatial_memory/evidence/scene22/field-surface-audit.json").read_text())
    baseline = json.loads((ROOT / "docs/local_spatial_memory/evidence/task-target-design/repeated_surface_coordinate.json").read_text())
    with np.load(args.captures / "field22-a.npz") as a:
        origin = a["base_xyz"][0]
        yaw = Rotation.from_euler("z", Rotation.from_quat(a["quat_xyzw"][0]).as_euler("zyx")[0]).as_matrix()
        local = (a["xyz"] - origin) @ yaw
    radii = dict(wall_below=.075, wall_side=.10, raised_middle=.065, raised_upper=.045)
    marks = []
    for name, (u0, u1, z0, z1) in spec["rois_m"].items():
        h, u = local @ spec["normal_axis"], local @ spec["horizontal_tangent"]
        mask = (abs(h - .657) < .10) & (u > u0) & (u < u1) & (local[:, 2] > z0) & (local[:, 2] < z1)
        normal, d = spec["plane_models_trained_on_A"][name]
        normal = np.asarray(normal)
        position = np.median(local[mask], axis=0)
        position += normal * (d - position @ normal)
        marks.append(dict(name=name, position_m=(yaw @ position + origin).tolist(), normal=(yaw @ normal).tolist(), radius_m=radii[name]))
    result = dict(method="A selects anchor coordinates/normals/radii; B/C/D replay fresh scans; E remains empirical reference only",
                  limitations=["No external truth or deliberate approach trajectory", "Offline origin uses recorded base pose and previously verified [0,0,.30] lidar mounting translation; live stream uses primary-lidar odometry directly",
                               "Production planar anchors conservatively refuse curvature, edges and insufficient support; unrefined anchors stay at their task-selected coordinates"],
                  sources={}, epochs={}, runtime_seconds=None)
    start = time.monotonic()
    with tempfile.TemporaryDirectory() as directory:
        store = TaskMarks(Path(directory) / "marks.json")
        snapshot = dict(status="ok", fresh=True, session="7", frame="map", pose_ns="1")
        store.set(dict(marks=marks), snapshot)
        for epoch in "bcd":
            path = args.captures / f"field22-{epoch}.npz"
            metadata = json.loads(path.with_suffix(".json").read_text())
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            assert digest == metadata["sha256"] == spec["epochs"][epoch]["sha256"]
            result["sources"][epoch] = dict(sha256=digest, source=metadata["sources"]["reg"])
            states, reasons = {m["name"]: Counter() for m in marks}, {m["name"]: Counter() for m in marks}
            with np.load(path) as data:
                for scan, stamp in enumerate(data["stamp_ns"]):
                    points = data["xyz"][data["offsets"][scan]:data["offsets"][scan + 1]]
                    sensor_origin = data["base_xyz"][scan] + Rotation.from_quat(data["quat_xyzw"][scan]).apply([0, 0, .30])
                    store.observe("7", int(stamp), points, sensor_origin, source_id=metadata["sources"]["reg"]["gid"])
                    snapshot["pose_ns"] = str(stamp)
                    reply = store.get(dict(diagnostics=True), snapshot)
                    for mark in reply["marks"]:
                        states[mark["name"]][mark["state"]] += 1
                        reasons[mark["name"]][mark["details"]["surface"].get("status", "none")] += 1
                result["epochs"][epoch] = {}
                for mark in reply["marks"]:
                    name = mark["name"]
                    normal, d = spec["plane_models_trained_on_A"][name]
                    offset = float((((np.asarray(mark["position_m"]) - origin) @ yaw) @ normal - d) * 1000)
                    result["epochs"][epoch][name] = dict(states=dict(states[name]), support_reasons=dict(reasons[name]),
                        final_state=mark["state"], quality=mark["quality"], accepted_groups=len(mark["details"]["surface"]["groups"]),
                        final_normal_offset_from_A_mm=offset,
                        delta_to_E_empirical_reference_mm=offset - baseline["rois"][name]["E_reference_offset_from_A_mm"])
    result["runtime_seconds"] = time.monotonic() - start
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf8")
    print(json.dumps(result["epochs"], indent=2))
    print("runtime_seconds", result["runtime_seconds"])


if __name__ == "__main__":
    main()
