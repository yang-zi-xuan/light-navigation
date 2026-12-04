"""Bounded background estimates for unlabelled, independently reobserved planes.

The point pool is never changed. observe() consumes NEW registered frames, with a
verified session and sensor origin supplied by the acquisition adapter. freeze()
returns an immutable transform for the complete render stream. Every input row is
returned exactly once, with a boolean indicating an estimated coordinate.

Local indexing cells select support only. Output remains floating point XYZ.
This estimator corrects only a validated local normal constraint. Quadratic height
patches require repeatable curvature and held-out improvement over a plane. It
inherits LIO/registration bias and does not certify absolute millimetre accuracy.
Unsupported curvature, edges, layers and unverified cells retain raw XYZ.
"""
from collections import OrderedDict
import threading

import numpy as np

from stable_surface import Grid, compatible, local_plane


def _support_polygon(tangent):
    # Extreme measured points in cyclic order define an inscribed polygon.
    # Eight fixed directions bound storage and the cost of testing a rendered
    # chunk. Unobserved corners outside the polygon keep their raw geometry.
    directions = np.array([[1, 0], [1, 1], [0, 1], [-1, 1],
                           [-1, 0], [-1, -1], [0, -1], [1, -1]])
    vertices = tangent[np.argmax(tangent @ directions.T, axis=0)]
    edges = np.roll(vertices, -1, axis=0) - vertices
    outward = np.column_stack((edges[:, 1], -edges[:, 0]))
    return np.column_stack((outward, np.sum(outward * vertices, axis=1)))


def _inside_polygon(tangent, planes):
    projections = np.einsum('...ij,...j->...i', planes[..., :2], tangent)
    return (projections <= planes[..., 2] + 1e-12).all(axis=-1)


def _features(tangent):
    u, v = (tangent/.1).T
    return np.column_stack((np.ones(len(u)), u, v, u*u, u*v, v*v))


def _height(model, delta):
    coefficients = model.get('coefficients')
    if coefficients is None:
        return np.zeros(len(delta))
    return _features(delta @ model['tangents']) @ coefficients


def _quadratic_coefficients(tangent, height):
    design = _features(tangent)
    if len(design) < 72 or np.linalg.cond(design) > 60:
        return None
    coefficients = np.linalg.lstsq(design, height, rcond=None)[0]
    for _ in range(2):
        residual = height-design @ coefficients
        median = np.median(residual)
        scale = max(.0008, 1.4826*np.median(abs(residual-median)))
        weights = np.minimum(1., 1.5*scale/np.maximum(abs(residual-median), 1e-9))
        root = np.sqrt(weights)
        coefficients = np.linalg.lstsq(design*root[:, None], height*root, rcond=None)[0]
    return coefficients


def _curve_compatible(tangent, residual):
    if abs(np.median(residual)) > .002 or np.percentile(abs(residual), 90) > .012:
        return False
    cells = np.floor(tangent/.035).astype(np.int32)
    _, inverse, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    valid = np.flatnonzero(counts >= 6)
    if len(valid) < 4:
        return False
    for cell in valid:
        values = residual[inverse == cell]
        median = np.median(values)
        error = 1.86*np.median(abs(values-median))/np.sqrt(len(values))
        if abs(median) > .002+2*error:
            return False
    hist, _ = np.histogram(residual, bins=np.arange(-.026, .0261, .004))
    for i in range(1, len(hist)-1):
        peak = min(hist[:i].max(), hist[i+1:].max())
        if peak >= max(6, len(residual)*.09) and hist[i] < .38*peak:
            return False
    return True


def _points(value):
    points = np.asarray(value)
    if points.ndim != 2 or points.shape[1] != 3 or points.dtype.kind != 'f':
        raise ValueError('expected floating point Nx3 map coordinates')
    if len(points) > 400000:
        raise ValueError('one observation exceeds the bounded acquisition size')
    return points[np.isfinite(points).all(axis=1)].astype(np.float32, copy=False)


class _Frozen:
    def __init__(self, session, version, patch_m, models, max_correction_m):
        self.session, self.version, self.patch_m = session, version, patch_m
        self.max_correction_m = max_correction_m
        self.model_count = len(models)
        self.keys = np.array(sorted(models), dtype=np.int64)
        self.centers = np.array([models[k]['center'] for k in self.keys], dtype=float).reshape(-1, 3)
        self.normals = np.array([models[k]['normal'] for k in self.keys], dtype=float).reshape(-1, 3)
        self.tangents = np.array([models[k]['tangents'] for k in self.keys], dtype=float).reshape(-1, 3, 2)
        self.bounds = np.array([models[k]['bounds'] for k in self.keys], dtype=float).reshape(-1, 2, 2)
        self.polygons = np.array([models[k]['polygon'] for k in self.keys], dtype=float).reshape(-1, 8, 3)
        self.coefficients = np.array([models[k].get('coefficients', np.zeros(6)) for k in self.keys], dtype=float).reshape(-1, 6)
        self.kinds = [models[k].get('kind', 'plane') for k in self.keys]

    def __call__(self, chunks):
        for source in chunks:
            source = np.asarray(source)
            if source.ndim != 2 or source.shape[1] != 3 or source.dtype.kind != 'f':
                raise ValueError('complete cloud chunks must contain floating Nx3 XYZ')
            # Keep temporary point and index buffers bounded even for large callers.
            for offset in range(0, len(source), 65536):
                raw = source[offset:offset+65536]
                result = raw.copy()
                corrected = np.zeros(len(raw), dtype=bool)
                if self.model_count:
                    finite = np.isfinite(raw).all(axis=1)
                    rows = np.flatnonzero(finite)
                    cells = np.floor(raw[rows]/self.patch_m).astype(np.int64)
                    in_range = (np.abs(cells) < 2**19).all(axis=1)
                    rows, cells = rows[in_range], cells[in_range]
                    keys = Grid.pack(cells)
                    at = np.searchsorted(self.keys, keys)
                    at = np.minimum(at, self.model_count-1)
                    matched = self.keys[at] == keys
                    rows, at = rows[matched], at[matched]
                    delta = raw[rows]-self.centers[at]
                    residual = np.einsum('ij,ij->i', delta, self.normals[at])
                    tangent = np.einsum('ij,ijk->ik', delta, self.tangents[at])
                    residual -= np.einsum('ij,ij->i', _features(tangent), self.coefficients[at])
                    supported = ((tangent >= self.bounds[at, 0]).all(axis=1) &
                                 (tangent <= self.bounds[at, 1]).all(axis=1) & (np.abs(residual) <= .020))
                    candidates = np.flatnonzero(supported)
                    supported[candidates] = _inside_polygon(tangent[candidates], self.polygons[at[candidates]])
                    rows, at, residual = rows[supported], at[supported], residual[supported]
                    shift = np.clip(residual, -self.max_correction_m, self.max_correction_m)
                    result[rows] = raw[rows]-shift[:, None]*self.normals[at]
                    corrected[rows] = np.abs(shift) > 1e-8
                yield result, corrected

    def constraint(self, position_m, normal=None):
        """Intersect a supplied normal ray with this frozen local surface only."""
        response = dict(status='unsupported', session=self.session, version=self.version)
        point = np.asarray(position_m, dtype=float)
        if point.shape != (3,) or not np.isfinite(point).all():
            raise ValueError('finite position_m required')
        if not self.model_count:
            return response
        cell = np.floor(point/self.patch_m).astype(np.int64)
        if (np.abs(cell) >= 2**19).any():
            return response
        key = Grid.pack(cell)
        index = int(np.searchsorted(self.keys, key))
        if index >= self.model_count or self.keys[index] != key:
            return response
        base_normal, tangents = self.normals[index], self.tangents[index]
        direction = base_normal.copy() if normal is None else np.asarray(normal, dtype=float)
        if direction.shape != (3,) or not np.isfinite(direction).all() or np.linalg.norm(direction) < 1e-8:
            raise ValueError('finite nonzero normal required')
        direction = direction/np.linalg.norm(direction)
        delta = point-self.centers[index]
        uv = delta @ tangents
        if ((uv < self.bounds[index, 0]).any() or (uv > self.bounds[index, 1]).any()
                or not _inside_polygon(uv, self.polygons[index])):
            return response
        u, v = uv/.1
        du, dv = direction @ tangents/.1
        c = self.coefficients[index]
        quadratic = -(c[3]*du*du+c[4]*du*dv+c[5]*dv*dv)
        linear = direction @ base_normal-(c[1]*du+c[2]*dv+2*c[3]*u*du+c[4]*(u*dv+v*du)+2*c[5]*v*dv)
        constant = delta @ base_normal-np.array([1., u, v, u*u, u*v, v*v]) @ c
        roots = []
        if abs(quadratic) < 1e-10:
            if abs(linear) > 1e-6:
                roots = [-constant/linear]
        else:
            roots = [r.real for r in np.roots([quadratic, linear, constant]) if abs(r.imag) < 1e-10]
        candidates = []
        for shift in roots:
            if abs(shift) > self.max_correction_m:
                continue
            position = point+shift*direction
            local = (position-self.centers[index]) @ tangents
            if ((local < self.bounds[index, 0]).any() or (local > self.bounds[index, 1]).any()
                    or not _inside_polygon(local, self.polygons[index])):
                continue
            u, v = local/.1
            gradient = np.array([c[1]+2*c[3]*u+c[4]*v, c[2]+c[4]*u+2*c[5]*v])/.1
            surface_normal = base_normal-tangents @ gradient
            surface_normal /= np.linalg.norm(surface_normal)
            if abs(surface_normal @ direction) < .8:
                continue
            if surface_normal @ direction < 0:
                surface_normal = -surface_normal
            candidates.append((position, surface_normal, shift))
        if len(candidates) != 1:
            response['status'] = 'conflict'
            return response
        position, surface_normal, shift = candidates[0]
        response.update(status='ok', position_m=position.tolist(), normal=surface_normal.tolist(),
                        model_kind=self.kinds[index], normal_shift_m=float(shift))
        return response


class SurfaceMap:
    """Prioritised, capped support collection plus held-out temporal validation.

    Defaults: 12 cm cells with 3.5 cm overlapping halos; at most 2048 patches,
    twelve 0.5 s observation groups and 96 support points/group/patch. Numeric
    retained support is at most 27 MiB. Per frame at most 96 patches are updated,
    half nearest and half rotating. At most eight patches are fitted per frame.
    At least nine CLOSED groups are required, so reusing one frame cannot improve
    confidence. The newest three groups are held out of the estimate.
    """
    def __init__(self, max_patches=2048, patches_per_frame=96, fits_per_frame=8,
                 group_points=96, group_ns=500_000_000, max_correction_m=.008):
        for name, value, lo, hi in (('max_patches', max_patches, 1, 2048),
                                   ('patches_per_frame', patches_per_frame, 2, 256),
                                   ('fits_per_frame', fits_per_frame, 1, 32),
                                   ('group_points', group_points, 32, 96),
                                   ('group_ns', group_ns, 100_000_000, 5_000_000_000)):
            if type(value) is not int or not lo <= value <= hi:
                raise ValueError('invalid '+name)
        if not 0 < max_correction_m <= .008:
            raise ValueError('normal correction must be positive and at most 8 mm')
        self.max_patches, self.patches_per_frame = max_patches, patches_per_frame
        self.fits_per_frame, self.group_points, self.group_ns = fits_per_frame, group_points, group_ns
        self.max_correction_m = float(max_correction_m)
        self.patch_m, self.halo_m = .12, .035
        self.patches, self.models = OrderedDict(), {}
        self.session, self.stamp, self.version, self.cursor, self.fit_cursor = None, -1, 0, 0, 0
        self.neighbours = np.array([(x, y, z) for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1)])
        self.lock = threading.RLock()

    def clear(self, session):
        with self.lock:
            self._clear(session)

    def _clear(self, session):
        self.session, self.stamp = session, -1
        self.patches.clear()
        self.models.clear()
        self.cursor = self.fit_cursor = 0
        self.version += 1

    def observe(self, session, stamp_ns, points, sensor_origin, reset=False):
        """Consume one synchronised registered frame; duplicate/out-of-order ignored."""
        if not isinstance(session, (str, int)) or not str(session) or isinstance(session, bool):
            raise ValueError('map session required')
        if type(stamp_ns) is not int or stamp_ns <= 0:
            raise ValueError('positive integral source timestamp required')
        origin = np.asarray(sensor_origin, dtype=float)
        if origin.shape != (3,) or not np.isfinite(origin).all():
            raise ValueError('finite map-frame sensor origin required')
        points = _points(points)
        with self.lock:
            if reset or str(session) != self.session:
                self._clear(str(session))
            if stamp_ns <= self.stamp:
                return dict(status='duplicate_or_old', **self._summary())
            self.stamp = stamp_ns
            # Work is local and has a horizontal radius. Height clipping belongs to
            # the source adapter which owns the gravity-aligned sole reference.
            points = points[np.linalg.norm(points[:, :2]-origin[:2], axis=1) <= 4.2]
            if not len(points):
                return dict(status='empty_observation', **self._summary())
            grid = Grid(points, self.patch_m)
            keys = np.array(list(grid.groups), dtype=np.int64)
            centers = (grid.cells+.5)*self.patch_m
            near = np.argsort(np.linalg.norm(centers-origin, axis=1), kind='stable')
            budget = min(len(keys), self.patches_per_frame)
            selected = list(near[:budget//2])
            seen = set(selected)
            cursor = self.cursor % len(keys)
            for i in range(len(keys)):
                index = (cursor+i) % len(keys)
                if index not in seen:
                    selected.append(index)
                    seen.add(index)
                if len(selected) >= budget:
                    self.cursor = index+1
                    break
            epoch = stamp_ns//self.group_ns
            revoked = 0
            for index in selected:
                key, center = int(keys[index]), centers[index]
                support = [grid.indices(k) for k in grid.pack(grid.cells[index]+self.neighbours)]
                support = np.concatenate(support)
                subset = points[support]
                subset = subset[(np.abs(subset-center) <= self.patch_m/2+self.halo_m).all(axis=1)]
                if len(subset) < 12:
                    continue
                model = self.models.get(key)
                if model is not None:
                    delta = subset-model['center']
                    residual = delta @ model['normal']-_height(model, delta)
                    # New foreground or displaced static support revokes the old
                    # plane before any averaging, including in the same time group.
                    if abs(np.median(residual)) > .005 or np.percentile(abs(residual), 90) > .024:
                        self.models.pop(key)
                        self.patches.pop(key, None)
                        revoked += 1
                        self.version += 1
                if key not in self.patches:
                    while len(self.patches) >= self.max_patches:
                        removed, _ = self.patches.popitem(last=False)
                        if self.models.pop(removed, None) is not None:
                            self.version += 1
                    self.patches[key] = dict(center=center, groups=OrderedDict(), fitted_epoch=-1)
                patch = self.patches[key]
                self.patches.move_to_end(key)
                groups = patch['groups']
                merged = np.concatenate((groups[epoch], subset)) if epoch in groups else subset
                if len(merged) > self.group_points:
                    # Fit support is bounded; render output still includes all rows.
                    merged = merged[np.linspace(0, len(merged)-1, self.group_points, dtype=int)]
                groups[epoch] = merged.copy()
                while len(groups) > 12:
                    groups.popitem(last=False)
            # Fit scheduling rotates across all accumulated candidates, not only
            # the current nearest cells. A region can finish its delayed fit.
            eligible = [key for key, patch in self.patches.items()
                        if sum(g < epoch for g in patch['groups']) >= 9 and patch['fitted_epoch'] < epoch]
            fitted = accepted = 0
            if eligible:
                start = self.fit_cursor % len(eligible)
                for step in range(min(self.fits_per_frame, len(eligible))):
                    key = eligible[(start+step) % len(eligible)]
                    patch = self.patches[key]
                    model = self._fit(patch, epoch)
                    patch['fitted_epoch'] = epoch
                    fitted += 1
                    if model is None:
                        if self.models.pop(key, None) is not None:
                            self.version += 1
                            revoked += 1
                    else:
                        self.models[key] = model
                        self.version += 1
                        accepted += 1
                self.fit_cursor = start+fitted
            return dict(status='ok', updated_patches=len(selected), fitted_patches=fitted,
                        accepted_patches=accepted, revoked_patches=revoked, **self._summary())

    def _fit(self, patch, current_epoch):
        plane = self._fit_plane(patch, current_epoch)
        return plane if plane is not None else self._fit_quadratic(patch, current_epoch)

    def _fit_plane(self, patch, current_epoch):
        groups = [(epoch, points) for epoch, points in patch['groups'].items() if epoch < current_epoch][-9:]
        if len(groups) != 9:
            return None
        cohorts = []
        for start in (0, 3, 6):
            xyz = np.concatenate([points for _, points in groups[start:start+3]]).astype(float)
            times = np.concatenate([np.full(len(points), epoch, dtype=np.int64) for epoch, points in groups[start:start+3]])
            cohorts.append((xyz, times))
        first, second = [local_plane(xyz, times) for xyz, times in cohorts[:2]]
        if first is None or second is None:
            return None
        p, normal, _ = first
        q, other, _ = second
        if normal @ other < 0:
            other = -other
        if np.linalg.norm(normal-other) > .045 or abs((patch['center']-p) @ normal-(patch['center']-q) @ other) > .002:
            return None
        training = np.concatenate([v[0] for v in cohorts[:2]])
        train_times = np.concatenate([v[1] for v in cohorts[:2]])
        plane = local_plane(training, train_times)
        if plane is None:
            return None
        center, normal, tangents = plane
        # Equal observation-group weight, independent of scan density or proximity.
        offsets = np.array([np.median((pts-center) @ normal) for _, pts in groups[:6]])
        center = center+np.mean(offsets)*normal
        plane = center, normal, tangents
        if not all(compatible(xyz, times, plane, 6) for xyz, times in cohorts):
            return None
        # Held-out temporal offsets must agree; shared registration error remains.
        heldout = np.array([np.median((pts-center) @ normal) for _, pts in groups[6:]])
        if np.max(abs(heldout)) > .003:
            return None
        coordinates = (training-center) @ tangents
        bounds = np.percentile(coordinates, [3, 97], axis=0)
        return dict(kind='plane', center=center.copy(), normal=normal.copy(), tangents=tangents.copy(), bounds=bounds,
                    polygon=_support_polygon(coordinates),
                    group_count=9, heldout_offset_m=float(np.max(abs(heldout))))

    def _fit_quadratic(self, patch, current_epoch):
        groups = [(epoch, points) for epoch, points in patch['groups'].items() if epoch < current_epoch][-9:]
        if len(groups) != 9:
            return None
        cohorts = [np.concatenate([points for _, points in groups[start:start+3]]).astype(float) for start in (0, 3, 6)]
        training = np.concatenate(cohorts[:2])
        center = training.mean(axis=0)
        delta = training-center
        values, axes = np.linalg.eigh(delta.T @ delta/len(delta))
        if values[1] < .014**2 or values[0] > .45*values[1]:
            return None
        normal, tangents = axes[:, 0], axes[:, 1:]
        local = [(points-center) @ tangents for points in cohorts]
        heights = [(points-center) @ normal for points in cohorts]
        first, second = [_quadratic_coefficients(t, h) for t, h in zip(local[:2], heights[:2])]
        if first is None or second is None:
            return None
        # Curvature must recur in separate source-time cohorts, rather than fitting
        # noise from one sparse frame. Coefficients use tangent units of 0.1 m.
        hessian = lambda c: np.array([[2*c[3], c[4]], [c[4], 2*c[5]]])/.01
        if np.linalg.norm(hessian(first)-hessian(second), ord=2) > 1.5:
            return None
        bounds = np.percentile(np.concatenate(local[:2]), [3, 97], axis=0)
        probe = np.array([[u, v] for u in np.linspace(*bounds[:, 0], 3) for v in np.linspace(*bounds[:, 1], 3)])
        if np.max(abs(_features(probe) @ (first-second))) > .003:
            return None
        coefficients = _quadratic_coefficients(np.concatenate(local[:2]), np.concatenate(heights[:2]))
        if coefficients is None:
            return None
        curvature = np.max(abs(np.linalg.eigvalsh(hessian(coefficients))))
        if not 1.0 <= curvature <= 8.0:
            return None
        u, v = (probe/.1).T
        slopes = np.column_stack((coefficients[1]+2*coefficients[3]*u+coefficients[4]*v,
                                  coefficients[2]+coefficients[4]*u+2*coefficients[5]*v))/.1
        if np.max(np.linalg.norm(slopes, axis=1)) > .75:
            return None
        residuals = [h-_features(t) @ coefficients for t, h in zip(local, heights)]
        if not all(_curve_compatible(t, r) for t, r in zip(local, residuals)):
            return None
        raw_heldout = heights[2]-np.median(np.concatenate(heights[:2]))
        baseline = np.sqrt(np.mean(raw_heldout**2))
        error = np.sqrt(np.mean(residuals[2]**2))
        if error > .8*baseline or baseline-error < .0007:
            return None
        return dict(kind='quadratic', center=center, normal=normal, tangents=tangents,
                    coefficients=coefficients, bounds=bounds, polygon=_support_polygon(np.concatenate(local[:2])), group_count=9,
                    heldout_offset_m=float(abs(np.median(residuals[2]))),
                    heldout_rmse_m=float(error), curvature_max_per_m=float(curvature))

    def _summary(self):
        retained = sum(points.nbytes for patch in self.patches.values() for points in patch['groups'].values())
        return dict(session=self.session, version=self.version, retained_patches=len(self.patches),
                    model_count=len(self.models), support_bytes=retained,
                    max_correction_m=self.max_correction_m)

    def summary(self):
        with self.lock:
            return self._summary()

    def freeze(self, session):
        with self.lock:
            models = self.models if str(session) == self.session else {}
            return _Frozen(str(session), self.version, self.patch_m, models, self.max_correction_m)
