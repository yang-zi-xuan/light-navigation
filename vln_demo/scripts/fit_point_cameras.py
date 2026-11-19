#!/usr/bin/env python3
"""Fit a point-localization camera profile from surveyed landmarks and measured intrinsics."""
import argparse
import json
import sys
import tempfile
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agent_harness.point_localization import CAMERAS, CameraProfile, NavigationReference
from agent_harness.camera_timing import timing_bounds


def fit_reference(measurements):
    data = dict(measurements)
    if "fit_points" in data:
        samples = data.pop("fit_points")
        ref = np.asarray([p["reference_m"] for p in samples], dtype=float)
        body = np.asarray([p["body_m"] for p in samples], dtype=float)
        if (ref.shape != (len(samples), 3) or body.shape != ref.shape or len(samples) < 3
                or not np.isfinite(ref).all() or not np.isfinite(body).all()):
            raise ValueError("invalid navigation survey")
        ref_centered, body_centered = ref-ref.mean(axis=0), body-body.mean(axis=0)
        if min(np.linalg.matrix_rank(ref_centered), np.linalg.matrix_rank(body_centered)) < 2:
            raise ValueError("use three noncollinear navigation landmarks")
        if any(np.min(np.linalg.norm(ref-p["reference_m"], axis=1)) < 1e-5 for p in data["validation_points"]):
            raise ValueError("withhold independent navigation reference landmarks")
        u, _, vt = np.linalg.svd(ref_centered.T @ body_centered)
        fix = np.diag([1., 1., np.linalg.det(vt.T @ u.T)])
        rotation = vt.T @ fix @ u.T
        center = body.mean(axis=0) - rotation @ ref.mean(axis=0)
        if np.max(np.linalg.norm(ref @ rotation.T + center - body, axis=1)) > data["error_m"]:
            raise ValueError("navigation fit residual exceeds error_m")
        data.update(body_from_reference_rotation=rotation.tolist(), reference_center_body_m=center.tolist())
    NavigationReference(data)
    return data


def fit_profile(source, measurements):
    profile = dict(measurements)
    training = profile.pop("fit_points")
    body = np.asarray([p["body_m"] for p in training], dtype=float)
    pixels = np.asarray([p["pixel"] for p in training], dtype=float)
    if source not in CAMERAS or body.shape != (len(training), 3) or pixels.shape != (len(training), 2):
        raise ValueError("invalid source or landmark shape")
    if (len(training) < 6 or not np.isfinite(body).all() or not np.isfinite(pixels).all()
            or np.linalg.matrix_rank(body-body.mean(axis=0)) < 3):
        raise ValueError("use at least six noncoplanar fit landmarks in the working volume")
    if any(np.min(np.linalg.norm(body-np.asarray(p["body_m"]), axis=1)) < 1e-5
           for p in profile["validation_points"]):
        raise ValueError("validation landmarks must be independently withheld")
    fx, fy, cx, cy = profile["intrinsics"]
    k = np.asarray([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=float)
    distortion = np.asarray(profile["distortion"], dtype=float)
    ok, rotation_vector, translation = cv2.solvePnP(body, pixels, k, distortion, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("solvePnP failed")
    body_from_camera = cv2.Rodrigues(rotation_vector)[0].T
    profile["body_from_optical_rotation"] = body_from_camera.tolist()
    profile["optical_center_body_m"] = (-body_from_camera @ translation.ravel()).tolist()
    w, h = profile["jpeg_size"]
    # Use the exact same verification as the online tool, including held-out points.
    instance = CameraProfile(profile, {"source": source, "frame_id": profile["frame_id"],
                             "jpeg_width": w, "jpeg_height": h}, check_view=False)
    residuals = [np.linalg.norm(instance.project_body(p)-uv) for p, uv in zip(body, pixels)]
    if max(residuals) > instance.pixel_error:
        raise ValueError("fit landmark exceeds measured pixel tolerance")
    return profile


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("measurements", type=Path)
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    try:
        document = json.loads(args.measurements.read_text())
        inputs, timing = document.get("profiles", {}), document.get("timing_profiles", {})
        if not inputs and not timing:
            raise ValueError("no camera or timing profiles")
        for name, profile in timing.items():
            if name not in CAMERAS:
                raise ValueError("unknown timing source")
            timing_bounds(profile)
        result = {"version": 1, "timing_profiles": timing,
                  "profiles": {name: fit_profile(name, d) for name, d in inputs.items()}}
        if inputs:
            result["navigation_reference"] = fit_reference(document["navigation_reference"])
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode="w", dir=str(args.output.parent), delete=False) as tmp:
            json.dump(result, tmp, ensure_ascii=False, indent=2, allow_nan=False)
            tmp.write("\n")
        Path(tmp.name).replace(args.output)
    except (OSError, TypeError, ValueError, KeyError, cv2.error) as exc:
        ap.exit(1, "Calibration failed: %s\n" % exc)
    print("Validated sources: " + ", ".join(sorted(set(result["profiles"]) | set(result["timing_profiles"]))))


if __name__ == "__main__":
    main()
