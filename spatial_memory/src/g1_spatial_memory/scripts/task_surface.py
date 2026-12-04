"""Bounded, scan-group normal refinement for task surface anchors.

The tangent coordinates stay at the task-selected reference. Groups consist of
distinct source scans, not repeated history-pool samples. Reported scatter is
empirical repeatability and is deliberately not advertised as calibrated error.
"""
from collections import deque
import math

import numpy as np


def fit_patch(points, reference, normal, radius):
    """Return one scan's local support, rejecting edges and weakly constrained fits."""
    delta = points - reference
    selected = delta[np.sum(delta * delta, axis=1) <= radius * radius]
    if len(selected) < 12:
        return None, "no_support"
    if len(selected) > 8192:
        return None, "support_budget"
    center = np.median(selected, axis=0)
    use = selected
    for _ in range(3):
        covariance = (use - center).T @ (use - center) / len(use)
        values, vectors = np.linalg.eigh(covariance)
        n = vectors[:, 0]
        residual = (selected - center) @ n
        median = np.median(residual)
        mad = 1.4826 * np.median(abs(residual - median))
        keep = abs(residual - median) <= max(.004, 3 * mad)
        if np.count_nonzero(keep) < max(12, .8 * len(selected)):
            return None, "mixed_surface"
        use = selected[keep]
        center = np.median(use, axis=0)
    if values[1] < .000025 or values[0] > .15 * values[1]:
        return None, "shape_unconstrained"
    if np.percentile(abs((selected - center) @ n), 90) > .012:
        return None, "mixed_surface"
    if normal is not None:
        if abs(float(n @ normal)) < math.cos(math.radians(20)):
            return None, "normal_conflict"
        if n @ normal < 0:
            n = -n
        axis = normal
    else:
        axis = n
    # Preserve the task's tangent location: surrounding support is required on
    # both tangent axes. A nearby isolated strip cannot pull the target sideways.
    tangents = vectors[:, 1:]
    tangent = use @ tangents
    if np.any(np.min(tangent, axis=0) > -.005) or np.any(np.max(tangent, axis=0) < .005):
        return None, "target_outside_support"
    # Test the actual intersection, including a supplied axis inclined to the
    # fitted normal. A one-sided diagonal patch can span both PCA axes while
    # every return still lies on one side of the target. Bearings surround the
    # intersection exactly when no empty angular gap reaches a half-turn.
    offset = float(np.median(use @ n) / (n @ axis))
    relative = tangent - offset * (axis @ tangents)
    relative = relative[np.any(relative != 0, axis=1)]
    angles = np.sort(np.arctan2(relative[:, 1], relative[:, 0]))
    if not len(angles) or np.diff(angles, append=angles[0] + 2 * np.pi).max() >= np.pi:
        return None, "target_outside_support"
    # Detect resolved curvature before a planar estimate can flatten it. The
    # first task estimator deliberately reports unsupported curved support;
    # the workstation's separate multi-model layer owns curved reconstruction.
    a, b = tangent.T
    design = np.column_stack((np.ones(len(use)), a, b, a * a, a * b, b * b))
    heights = use @ n
    fit, _, rank, _ = np.linalg.lstsq(design, heights, rcond=None)
    bending = design[:, 3:] @ fit[3:]
    if rank == 6 and len(use) >= 40 and np.ptp(bending) > .003:
        # Small sparse lidar patches can fit large quadratic coefficients from
        # noise. Require improvement on both disjoint held-out point subsets
        # before calling the curvature resolved. This is a model selection gate,
        # not an independence claim or an uncertainty bound.
        improvements = []
        for parity in (0, 1):
            train = np.arange(len(use)) % 2 == parity
            test = ~train
            curved = np.linalg.lstsq(design[train], heights[train], rcond=None)[0]
            planar = np.linalg.lstsq(design[train, :3], heights[train], rcond=None)[0]
            curved_error = float(np.mean((design[test] @ curved - heights[test]) ** 2))
            planar_error = float(np.mean((design[test, :3] @ planar - heights[test]) ** 2))
            improvements.append(curved_error < .75 * planar_error and math.sqrt(planar_error) - math.sqrt(curved_error) > .0005)
        if all(improvements):
            return None, "curved_surface_unsupported"
    # Intersect the fitted plane with the fixed tangent coordinate. This avoids
    # a changing lateral hit density moving an anchor on an inclined plane.
    if abs(offset) > .015:
        return None, "position_conflict"
    return {"offset": offset, "normal": n.tolist(), "count": len(use)}, "supported"


def ray_state(points, target, origin, radius):
    """Bounded evidence around the target bearing; empty returns remain unknown."""
    direction = target - origin
    distance = np.linalg.norm(direction)
    if distance < .1:
        return "unknown"
    direction /= distance
    rays = points - origin
    ranges = np.linalg.norm(rays, axis=1)
    valid = ranges > .05
    rays, ranges = rays[valid], ranges[valid]
    cosine = rays @ direction / ranges
    angle = min(.025, radius / distance * .35)
    hits = ranges[cosine >= math.cos(angle)]
    if len(hits) < 3:
        return "unknown"
    low, high = np.percentile(hits, [20, 80])
    if high < distance - .04:
        return "occluded"
    if low > distance + .05:
        return "passed_through"
    return "unknown"


class SurfaceObservation:
    """One active anchor's runtime scan group, bounded to twelve summaries."""
    def __init__(self):
        self.scans = deque(maxlen=12)
        self.last_stamp = 0
        self.free_scans = 0

    def reset(self):
        self.scans.clear()
        self.free_scans = 0

    def observe(self, record, stamp_ns, points, origin, source_id):
        if stamp_ns <= max(self.last_stamp, int(record.get("last_observation_ns", "0"))):
            return False
        if self.last_stamp and stamp_ns - self.last_stamp > 1_000_000_000:
            self.reset()
        self.last_stamp = stamp_ns
        surface = record["surface"]
        reference = np.asarray(surface["reference_m"], dtype=float)
        retained_axis = surface.get("constraint_axis", record.get("normal"))
        normal = np.asarray(retained_axis, dtype=float) if retained_axis is not None else None
        radius = surface["radius_m"]
        # A source handoff preserves the spatial estimate and requires fresh,
        # mutually agreeing groups before refining it again.
        if surface.get("source_id") != source_id:
            self.reset()
            surface.update(source_id=source_id, groups=[])
            for key in ("normal_estimate", "accepted_ns", "group_scatter_m", "external_refinement", "model_version", "model_kind"):
                surface.pop(key, None)
            record["quality"] = "coarse"
        conflict = int(surface.get("conflict_ns", "0"))
        if conflict and self.scans and self.scans[0][0] <= conflict:
            self.scans.clear()
        target = np.asarray(record["position_m"], dtype=float)
        visibility = ray_state(points, target, origin, radius)
        if visibility == "occluded":
            self.reset()
            record["state"] = "needs_view" if surface.get("conflict_ns") else "remembered"
            surface["status"] = "occluded"
            return True
        fit, reason = fit_patch(points, reference, normal, radius)
        surface["status"] = reason
        if fit is None:
            self.scans.clear()
            self.free_scans = self.free_scans + 1 if visibility == "passed_through" else 0
            if self.free_scans >= 3 or reason in ("mixed_surface", "normal_conflict", "position_conflict", "shape_unconstrained", "curved_surface_unsupported"):
                record.update(state="needs_view", quality="coarse")
                if self.free_scans >= 3 or reason in ("mixed_surface", "normal_conflict", "position_conflict"):
                    surface["conflict_ns"] = str(stamp_ns)
                    surface.pop("normal_estimate", None)
            else:
                record["state"] = "needs_view" if surface.get("conflict_ns") else "remembered"
            return True
        self.free_scans = 0
        if normal is None:
            normal = np.array(fit["normal"])
            if normal @ (origin - reference) < 0:
                normal = -normal
            record["normal"] = normal.tolist()
            # Recompute the signed offset after choosing outward orientation.
            fit, reason = fit_patch(points, reference, normal, radius)
            if fit is None:
                return False
        surface.setdefault("constraint_axis", normal.tolist())
        record.update(last_observation_ns=str(stamp_ns),
                      state="needs_view" if surface.get("conflict_ns") else "usable")
        self.scans.append((stamp_ns, fit["offset"]))
        if len(self.scans) < 4 or self.scans[-1][0] - self.scans[0][0] < 800_000_000:
            return True
        offsets = np.array([v for _, v in self.scans])
        group = dict(stamp_ns=str(stamp_ns), start_ns=str(self.scans[0][0]), offset_m=float(offsets.mean()),
                     scan_scatter_m=float(offsets.std(ddof=1)), scans=len(offsets))
        self.scans.clear()
        if group["scan_scatter_m"] > .006:
            record.update(state="needs_view", quality="coarse")
            surface["conflict_ns"] = str(stamp_ns)
            surface.pop("normal_estimate", None)
            return True
        groups = surface["groups"]
        if groups and abs(group["offset_m"] - groups[-1]["offset_m"]) > .004:
            record.update(state="needs_view", quality="coarse")
            surface["conflict_ns"] = str(stamp_ns)
            surface.pop("normal_estimate", None)
            # A conflicting group cannot erase the accepted support or start a
            # new unrelated surface. Reassociation requires an explicit set.
            return True
        groups.append(group)
        del groups[:-12]
        if len(groups) >= 2:
            # A contradictory layer/free-space observation needs two newly
            # completed, agreeing groups. One supported scan or a cached model
            # cannot silently restore a previously contradicted target.
            conflict = int(surface.get("conflict_ns", "0"))
            if conflict and sum(int(g.get("start_ns", g["stamp_ns"])) > conflict for g in groups) < 2:
                return True
            surface.pop("conflict_ns", None)
            # Equal independent-segment votes; dense scans cannot dominate.
            # This count is not a claim of statistical independence.
            offset = float(np.mean([g["offset_m"] for g in groups]))
            record["position_m"] = (reference + normal * offset).tolist()
            record["normal"] = normal.tolist()
            record["quality"] = "refined_normal"
            surface["offset_m"] = offset
            surface["group_scatter_m"] = float(np.std([g["offset_m"] for g in groups], ddof=1))
            surface["accepted_ns"] = str(stamp_ns)
            # Keep the independent estimate separate: external plane/quadratic
            # constraints also update offset_m and must not overwrite this
            # fallback's source, acceptance time or fixed tangent coordinates.
            surface["normal_estimate"] = dict(
                session=record["session"], source_id=source_id, accepted_ns=str(stamp_ns),
                position_m=record["position_m"].copy(), normal=normal.tolist(), offset_m=offset)
            surface["external_refinement"] = False
            surface.pop("model_version", None)
            surface.pop("model_kind", None)
            record["state"] = "usable"
        return True
