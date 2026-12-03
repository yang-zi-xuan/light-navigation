"""Conservative single-plane fit over the bounded sample returned by one MCP query."""
import numpy as np


def fit_region_plane(region):
    samples = region.get('points', [])
    result = dict(status='undetermined', scope='returned_samples_only',
                  query_truncated=bool(region.get('truncated')), frame=region.get('frame'),
                  sample_count=len(samples), eligible_points=0, distinct_cm_cells=0)

    def reject(reason):
        result['reason'] = reason
        return result

    if region.get('status') != 'ok':
        return reject('region_unavailable')
    if len(samples) > 128:
        return reject('sample_budget_exceeded')
    # Historical and occluded surfaces can still describe measured geometry. A point
    # with later contradictory line-of-sight evidence cannot support this fit.
    eligible = [p for p in samples if p.get('last_evidence') != 'passes'
                and p.get('visibility') != 'contradicted']
    result['eligible_points'] = len(eligible)
    if len(eligible) < 12:
        return reject('insufficient_points')
    xyz = np.array([[p['position'][axis] for axis in 'xyz'] for p in eligible])
    if not np.isfinite(xyz).all():
        return reject('invalid_coordinates')

    # Grid is only a density weight in this query frame. Residuals use every
    # original XYZ, including different heights that happen to share one cell.
    cells = np.floor((xyz-xyz.min(axis=0)) / .01).astype(np.int64)
    unique, cell_ids, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    cell_ids = cell_ids.reshape(-1)
    result['distinct_cm_cells'] = len(unique)
    if len(unique) < 12:
        return reject('insufficient_distinct_cells')
    weights = 1. / counts[cell_ids]
    center = np.average(xyz, axis=0, weights=weights)
    delta = xyz-center
    cov = (delta * weights[:, None]).T @ delta / weights.sum()
    eigenvalues, axes = np.linalg.eigh(cov)
    normal = axes[:, 0]
    # The normal sign is a deterministic convention, without a known approach side.
    if normal[np.argmax(np.abs(normal))] < 0:
        normal = -normal
    uv = delta @ axes[:, 1:]
    spans = np.ptp(uv, axis=0)
    if min(spans) < .06 or eigenvalues[1] < .012**2:
        return reject('insufficient_two_dimensional_extent')
    # Sparse clusters and two separate line traces can span a large bounding box.
    grid = np.minimum(2, np.floor(3*(uv-uv.min(axis=0))/spans)).astype(int)
    if len(np.unique(grid, axis=0)) < 6 or len(np.unique(grid[:,0])) < 3 or len(np.unique(grid[:,1])) < 3:
        return reject('insufficient_area_support')
    signed = delta @ normal
    rms = float(np.sqrt(np.average(signed**2, weights=weights)))
    peak = float(np.max(np.abs(signed)))
    if rms > .0025 or peak > .005 or eigenvalues[0] > .02*eigenvalues[1]:
        return reject('nonplanar_or_multiple_surfaces')
    # Reject two coherent layers inside the absolute error band. A density-weighted
    # 20% minimum on each side prevents one isolated noisy point from naming a layer.
    order = np.argsort(signed)
    cumulative = np.cumsum(weights[order])[:-1] / weights.sum()
    gaps = np.diff(signed[order])
    if np.any((gaps >= .002) & (cumulative >= .2) & (cumulative <= .8)):
        return reject('separated_residual_layers')
    # A shallow fold can stay inside the global residual band. Compare local normals
    # on opposite sides of four median cuts when each side independently spans area.
    for cut in (uv[:,0], uv[:,1], uv[:,0]+uv[:,1], uv[:,0]-uv[:,1]):
        median = np.median(cut)
        normals = []
        for side in (cut <= median, cut > median):
            if len(np.unique(cell_ids[side])) < 6:
                break
            local = xyz[side] - np.average(xyz[side], axis=0, weights=weights[side])
            local_cov = (local * weights[side,None]).T @ local / weights[side].sum()
            values, vectors = np.linalg.eigh(local_cov)
            if values[1] < .008**2 or values[0] > .03*values[1]:
                break
            normals.append(vectors[:,0])
        if len(normals) == 2 and abs(np.dot(normals[0], normals[1])) < np.cos(np.deg2rad(12)):
            return reject('inconsistent_local_normals')
    result.update(status='ok', model='single_plane', position_units='m', normal_units='unit_vector',
                  normal_sign='largest_absolute_component_positive', center_m=center.tolist(),
                  normal_xyz=normal.tolist(), rms_residual_m=rms, max_abs_residual_m=peak,
                  support_count=len(eligible), in_plane_spans_m=spans.tolist(),
                  support_bounds_m=dict(min_xyz=xyz.min(axis=0).tolist(), max_xyz=xyz.max(axis=0).tolist()),
                  basis='retained_measured_geometry', limitations=[
                      'Unmeasured space and the current pose of a moving surface remain unknown.',
                      'Residuals describe sample scatter. Sensor, localization and registration errors are uncalibrated.',
                      'Sub-resolution layers or folds can share one fitted plane.'])
    return result
