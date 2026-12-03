"""Observe-only live coordinate-refinement check in a unique temporary task.

Creates one deliberately offset surface mark, observes background corrections,
compares its frozen final position with later scans, then removes only this mark.
No robot motion, service restart or map reset occurs.
"""
import argparse
import json
from pathlib import Path
import sys
import time
import uuid
from urllib.request import Request, build_opener, ProxyHandler

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from task_surface import fit_patch

HTTP = build_opener(ProxyHandler({}))


def call(name, arguments):
    request = Request("http://127.0.0.1:9228/tools/call", data=json.dumps(dict(name=name, arguments=arguments)).encode(),
                      headers={"Content-Type": "application/json"})
    with HTTP.open(request, timeout=10) as response:
        result = json.load(response)
    if result.get("isError"):
        raise RuntimeError(str(result))
    return json.loads(next(c["text"] for c in result["content"] if c["type"] == "text"))


def frame(after=0):
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        with HTTP.open("http://127.0.0.1:18765/api/spatial-memory/observation?after=0", timeout=4) as response:
            head, payload = dict(response.headers), response.read()
        stamp = int(head.get("X-Spatial-Observation-Stamp-Ns", "0"))
        if head.get("X-Spatial-Observation-Status") == "ok" and payload and stamp > after:
            return dict(stamp_ns=stamp, session=head["X-Spatial-Session"],
                        generation=head["X-Spatial-Observation-Generation"], source=head["X-Spatial-Observation-Source"],
                        origin=np.array([float(v) for v in head["X-Spatial-Sensor-Origin"].split(",")]),
                        points=np.frombuffer(payload, dtype="<f4").reshape(-1, 3).copy())
        time.sleep(.10)
    raise RuntimeError("no fresh observation scan")


def choose_patch(frames):
    latest = frames[-1]
    points, origin = latest["points"], latest["origin"]
    distances = np.linalg.norm(points - origin, axis=1)
    candidates = np.flatnonzero((distances > .6) & (distances < 2.5) & (points[:, 2] > origin[2] - .8) & (points[:, 2] < origin[2] + .2))
    tree = cKDTree(points)
    scored = []
    for index in candidates[::max(1, len(candidates) // 150)]:
        support = points[tree.query_ball_point(points[index], .11)]
        if len(support) < 45:
            continue
        center = np.median(support, axis=0)
        values, axes = np.linalg.eigh(np.cov((support - center).T))
        normal = axes[:, 0]
        if abs(normal[2]) > .3 or values[1] < .0003 or values[0] / values[1] > .05:
            continue
        if normal @ (origin - center) < 0:
            normal = -normal
        center += normal * np.median((support - center) @ normal)
        estimates = [fit_patch(f["points"], center, normal, .10)[0] for f in frames]
        if any(e is None for e in estimates):
            continue
        offsets = np.array([e["offset"] for e in estimates])
        if offsets.std() > .002:
            continue
        center += normal * offsets.mean()
        scored.append((min(e["count"] for e in estimates), center, normal))
    if not scored:
        raise RuntimeError("no repeatedly supported vertical plane in current scans")
    scored.sort(key=lambda r: r[0], reverse=True)
    return scored[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=int, default=16)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    task = "validation_normal_" + uuid.uuid4().hex[:12]
    record = dict(task=task, limits=["Same registered LIO source, no external metrology or robot motion",
                                   "Final position is frozen before five subsequent scan references are collected"], scans=[], queries=[])
    frames, created = [], False
    try:
        for _ in range(5):
            frames.append(frame(frames[-1]["stamp_ns"] if frames else 0))
        assert len({f["session"] for f in frames}) == 1
        count, center, normal = choose_patch(frames)
        initial = center + .003 * normal
        record.update(session=frames[-1]["session"], center_m=center.tolist(), normal=normal.tolist(), initial_m=initial.tolist(),
                      radius_m=.10, min_support_points=count, requested_offset_mm=3)
        record["set"] = call("set_spatial_marks", dict(task=task, request_id=task + "_create", session=record["session"],
                             marks=[dict(name="probe", position_m=initial.tolist(), normal=normal.tolist(), radius_m=.10)]))
        created = True
        print("created", task, "support", count, flush=True)
        stop = time.monotonic() + args.seconds
        while time.monotonic() < stop:
            current = frame(frames[-1]["stamp_ns"])
            if current["session"] != record["session"]:
                raise RuntimeError("map session changed during check")
            frames.append(current)
            result = call("get_spatial_marks", dict(task=task, names=["probe"], frame="map", diagnostics=True))
            mark = result["marks"][0]
            measured, reason = fit_patch(current["points"], center, normal, .10)
            delta = float((np.asarray(mark["position_m"]) - center) @ normal) if mark["position_m"] else None
            record["queries"].append(dict(stamp_ns=str(current["stamp_ns"]), state=mark["state"], quality=mark["quality"],
                                           position_m=mark["position_m"], coordinate_normal_mm=delta * 1000 if delta is not None else None,
                                           scan_offset_mm=measured["offset"] * 1000 if measured else None, support=reason))
            time.sleep(.5)
        final = call("get_spatial_marks", dict(task=task, names=["probe"], diagnostics=True))["marks"][0]
        record["final"] = final
        final_position = np.array(final["position_m"])
        holdout = []
        boundary = max(frames[-1]["stamp_ns"], int(final.get("details", {}).get("last_observation_ns", "0")))
        # Take a fresh post-query cutoff before evaluating future scans. This
        # prevents an already published but not locally fetched scan being called
        # held-out after a slow coordinate query.
        cutoff = frame(boundary)
        frames.append(cutoff)
        for _ in range(5):
            current = frame(frames[-1]["stamp_ns"])
            if current["session"] != record["session"]:
                raise RuntimeError("map session changed during holdout")
            frames.append(current)
            measured, reason = fit_patch(current["points"], center, normal, .10)
            if measured:
                holdout.append(dict(stamp_ns=str(current["stamp_ns"]), scan_offset_mm=measured["offset"] * 1000,
                                    initial_delta_mm=float(((initial - center) @ normal - measured["offset"]) * 1000),
                                    final_delta_mm=float(((final_position - center) @ normal - measured["offset"]) * 1000)))
        record["later_scans"] = holdout
        record["summary"] = dict(later_scans=len(holdout),
                                 initial_abs_delta_median_mm=float(np.median([abs(r["initial_delta_mm"]) for r in holdout])) if holdout else None,
                                 final_abs_delta_median_mm=float(np.median([abs(r["final_delta_mm"]) for r in holdout])) if holdout else None)
        print(json.dumps(record["summary"]), flush=True)
    except Exception as error:
        record["error"] = repr(error)
        raise
    finally:
        if created:
            try:
                record["cleanup"] = call("remove_spatial_marks", dict(task=task, request_id=task + "_remove", names=["probe"]))
            except Exception as error:
                record["cleanup_error"] = repr(error)
        if frames:
            np.savez_compressed(args.output / (task + ".npz"), xyz=np.concatenate([f["points"] for f in frames]),
                                offsets=np.r_[0, np.cumsum([len(f["points"]) for f in frames])],
                                stamp_ns=np.array([f["stamp_ns"] for f in frames], dtype=np.int64))
            record["scans"] = [{k: v.tolist() if isinstance(v, np.ndarray) else str(v) if k == "stamp_ns" else v
                                for k, v in f.items() if k != "points"} for f in frames]
        (args.output / (task + ".json")).write_text(json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf8")


if __name__ == "__main__":
    main()
