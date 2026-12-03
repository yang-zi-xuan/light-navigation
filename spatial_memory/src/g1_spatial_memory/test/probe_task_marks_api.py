"""Live multi-anchor refinement and known-correspondence API checks; no robot motion."""
import argparse
from collections import Counter
import json
from pathlib import Path
import time
import uuid

import numpy as np

from probe_task_marks_live import HTTP, call, frame, choose_patch
from task_surface import fit_patch


def health():
    with HTTP.open("http://127.0.0.1:9228/health", timeout=5) as response:
        return json.load(response)


def summarize(record):
    """Report measured states and time gates without recasting degraded data as usable."""
    rows = [mark for query in record['queries'] for mark in query['marks']]
    reasons, source_ages = Counter(), []
    for query in record['queries']:
        frame_info = query.get('frame_observation') or {}
        for mark in query['marks']:
            detail = mark['details']
            observed = int(detail.get('last_observation_ns', '0'))
            now = int(frame_info.get('map_pose_ns') or 0)
            if observed and now:
                source_ages.append((now - observed) * 1e-9)
            if mark['state'] == 'usable':
                continue
            if detail['state'] != 'usable':
                reasons['stored_' + detail['state'] + ':' + str(detail['surface'].get('status'))] += 1
            elif not frame_info:
                reasons['query_time_metadata_missing'] += 1
            elif not frame_info.get('map_fresh'):
                reasons['scene_not_fresh:' + str(frame_info.get('map_status'))] += 1
            elif not observed or now - observed > 2_000_000_000:
                reasons['anchor_evidence_older_than_2s'] += 1
            else:
                reasons['unexplained_query_downgrade'] += 1
    before, after = record.get('health_before', {}), record.get('health_after', {})
    cutoff = int(record.get('heldout_cutoff_ns', '0'))
    later = [row for values in record.get('later_scans', {}).values() for row in values]
    return dict(task=record['task'], error=record.get('error'), session=record.get('session'),
        queries=len(record['queries']), mark_observations=len(rows),
        output_states=dict(Counter(row['state'] for row in rows)),
        stored_states=dict(Counter(row['details']['state'] for row in rows)),
        support_status=dict(Counter(str(row['details']['surface'].get('status')) for row in rows)),
        downgrade_reasons=dict(reasons),
        observation_age_vs_query_pose_s=dict(min=min(source_ages), max=max(source_ages), median=float(np.median(source_ages))) if source_ages else None,
        all_holdout_scans_after_frozen_coordinate_cutoff=bool(later) and cutoff > 0 and all(int(row['stamp_ns']) > cutoff for row in later),
        surface_summary=record.get('surface_summary'),
        health={key:[before.get(key), after.get(key)] for key in
                ('observation_frames','observation_gaps','fusion_resets','surface_models','surface_volume_skips')},
        cleanup=record.get('cleanup'), cleanup_error=record.get('cleanup_error'),
        limitations=['Adjacent named positions share one observed planar patch; this checks scheduling, not independently moving objects.',
                     'Reference is five newer registered lidar scans after freezing the estimated coordinates, without external ground truth or approach motion.',
                     'A remembered or needs_view result retains that meaning; submillimetre repeatability does not imply current visibility or absolute accuracy.'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=int, default=26)
    parser.add_argument("--marks", type=int, choices=(6, 8), default=6)
    parser.add_argument("--surface-only", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    task = "validation_api_" + uuid.uuid4().hex[:12]
    record, frames, created = dict(task=task, queries=[], rigid_data_test={}), [], []
    try:
        record["health_before"] = health()
        ready_deadline = time.monotonic() + 45
        while record["health_before"]["status"] != "ready" and time.monotonic() < ready_deadline:
            time.sleep(.15)
            record["health_before"] = health()
        if record["health_before"]["status"] != "ready":
            raise RuntimeError("service must be ready before this check")
        initial_query = call('get_spatial_marks', dict(task=task))
        record['runtime_frame_observation'] = initial_query.get('frame_observation')
        if not {'map_pose_ns', 'map_fresh', 'map_status'} <= set(initial_query.get('frame_observation') or {}):
            raise RuntimeError('running service lacks required source-time diagnostics')
        for _ in range(5):
            frames.append(frame(frames[-1]["stamp_ns"] if frames else 0))
        _, center, normal = choose_patch(frames)
        tangent = np.cross(normal, [0, 0, 1])
        tangent /= np.linalg.norm(tangent)
        vertical = np.cross(normal, tangent)
        horizontal = (-.02, 0, .02) if args.marks == 6 else (-.018, -.006, .006, .018)
        centers = [center + u * tangent + v * vertical for v in (-.015, .015) for u in horizontal]
        names = ["surface" + str(i) for i in range(args.marks)]
        initial = [point + normal * .003 for point in centers]
        session = frames[-1]["session"]
        marks = [dict(name=name, position_m=point.tolist(), normal=normal.tolist(), radius_m=.10) for name, point in zip(names, initial)]
        record.update(session=session, centers_m=[p.tolist() for p in centers], normal=normal.tolist(), initial_m=[p.tolist() for p in initial])
        record["set"] = call("set_spatial_marks", dict(task=task, session=session, request_id=task + "_surfaces", marks=marks))
        created.extend(names)
        print("created", task, len(names), "surfaces", flush=True)
        stop = time.monotonic() + args.seconds
        while time.monotonic() < stop:
            current = frame(frames[-1]["stamp_ns"])
            frames.append(current)
            if current["session"] != session:
                raise RuntimeError("map session changed")
            reply = call("get_spatial_marks", dict(task=task, names=names, diagnostics=True))
            record["queries"].append(dict(stamp_ns=str(current["stamp_ns"]), marks=reply["marks"],
                                           frame_observation=reply.get('frame_observation')))
            time.sleep(.65)
        final = call("get_spatial_marks", dict(task=task, names=names, diagnostics=True))
        record["final"] = final
        cutoff = frame(max(int(m["details"]["last_observation_ns"]) for m in final["marks"]))
        frames.append(cutoff)
        record['heldout_cutoff_ns'] = str(cutoff['stamp_ns'])
        holdout = {name: [] for name in names}
        for _ in range(5):
            current = frame(frames[-1]["stamp_ns"])
            frames.append(current)
            for index, name in enumerate(names):
                fit, reason = fit_patch(current["points"], centers[index], normal, .10)
                if fit:
                    position = np.array(final["marks"][index]["position_m"])
                    holdout[name].append(dict(stamp_ns=str(current["stamp_ns"]),
                        initial_delta_mm=float(((initial[index] - centers[index]) @ normal - fit["offset"]) * 1000),
                        final_delta_mm=float(((position - centers[index]) @ normal - fit["offset"]) * 1000)))
        record["later_scans"] = holdout
        record["surface_summary"] = {m["name"]: dict(state=m["state"], quality=m["quality"],
            scan_groups=len(m["details"]["surface"]["groups"]), last_observation_ns=m["details"]["last_observation_ns"],
            external_refinement=m["details"]["surface"].get("external_refinement", False),
            model_version=m["details"]["surface"].get("model_version"),
            initial_abs_delta_median_mm=float(np.median([abs(r["initial_delta_mm"]) for r in holdout[m["name"]]])) if holdout[m["name"]] else None,
            final_abs_delta_median_mm=float(np.median([abs(r["final_delta_mm"]) for r in holdout[m["name"]]])) if holdout[m["name"]] else None)
            for m in final["marks"]}
        print(json.dumps(record["surface_summary"]), flush=True)
        if args.surface_only:
            record["health_after"] = health()
            return

        # These inputs are explicit virtual geometry used solely to validate the
        # public rigid-group data path, not observations of a moving real object.
        coords = np.array([[1, 0, 0], [1, .1, 0], [1, 0, .1], [1, .1, .1], [1, .04, .03]])
        rigid_names = ["rigid" + str(i) for i in range(5)]
        call("set_spatial_marks", dict(task=task, request_id=task + "_rigid_init", marks=[dict(name=n, mode="rigid", group="virtual_board", position_m=p.tolist()) for n, p in zip(rigid_names, coords)]))
        created.extend(rigid_names)
        angle = .17
        rotation = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
        expected = coords @ rotation.T + [.06, -.03, .02]
        updated = call("set_spatial_marks", dict(task=task, request_id=task + "_rigid_move", marks=[dict(name=n, mode="rigid", group="virtual_board", position_m=p.tolist()) for n, p in zip(rigid_names[:4], expected[:4])]))
        actual = {m["name"]: m for m in call("get_spatial_marks", dict(task=task, names=rigid_names))["marks"]}
        error = max(float(np.linalg.norm(np.array(actual[name]["position_m"]) - target)) for name, target in zip(rigid_names, expected))
        record["rigid_data_test"].update(kind="virtual_known_correspondences_no_physical_motion", update=updated, maximum_coordinate_error_m=error)
        assert updated["groups"][0]["status"] == "confirmed" and error < 1e-7
        line_names = ["line" + str(i) for i in range(3)]
        line = [dict(name=n, mode="rigid", group="virtual_line", position_m=[1, i * .1, .3]) for i, n in enumerate(line_names)]
        call("set_spatial_marks", dict(task=task, request_id=task + "_line_init", marks=line))
        created.extend(line_names)
        for mark in line:
            mark["position_m"][0] += .05
        rejected = call("set_spatial_marks", dict(task=task, request_id=task + "_line_move", marks=line))
        record["rigid_data_test"]["collinear"] = rejected
        assert rejected["groups"][0]["status"] == "rigid_correspondences_collinear"
        assert all(m["state"] == "needs_view" and m["position_m"][0] == 1 for m in rejected["marks"])
        record["health_after"] = health()
        print("rigid API checks passed", error, flush=True)
    except Exception as error:
        record["error"] = repr(error)
        raise
    finally:
        if created:
            try:
                record["cleanup"] = call("remove_spatial_marks", dict(task=task, request_id=task + "_cleanup", names=created, dependents="cascade"))
            except Exception as error:
                record["cleanup_error"] = repr(error)
        if frames:
            np.savez_compressed(args.output / (task + ".npz"), xyz=np.concatenate([f["points"] for f in frames]),
                                offsets=np.r_[0, np.cumsum([len(f["points"]) for f in frames])],
                                stamp_ns=np.array([f["stamp_ns"] for f in frames], dtype=np.int64))
            record["scans"] = [{k: v.tolist() if isinstance(v, np.ndarray) else str(v) if k == "stamp_ns" else v
                                for k, v in f.items() if k != "points"} for f in frames]
        (args.output / (task + ".json")).write_text(json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf8")
        (args.output / (task + "_summary.json")).write_text(json.dumps(summarize(record), indent=2, allow_nan=False) + "\n", encoding="utf8")


if __name__ == "__main__":
    main()
