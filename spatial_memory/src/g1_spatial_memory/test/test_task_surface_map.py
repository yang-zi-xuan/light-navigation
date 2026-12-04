"""Known geometry checks for unmarked background refinement and safe fallback."""
from pathlib import Path
import sys
import unittest

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE/'scripts'))
from task_surface_map import SurfaceMap
from task_surface import fit_patch
from task_views import TaskViews


def plane(rng, n=1400, x=1.26, noise=.005):
    return np.column_stack((x+rng.normal(0, noise, n), rng.uniform(.02, .58, n),
                            rng.uniform(.02, .58, n))).astype(np.float32)


def observe(model, producer, frames=24):
    reports = []
    for index in range(frames):
        reports.append(model.observe('test', 1_000_000_000+index*600_000_000, producer(index), [0, 0, .3]))
    return reports


class SurfaceMapTests(unittest.TestCase):
    def test_oblique_single_sided_scan_does_not_refine_missing_anchor(self):
        rng = np.random.default_rng(17)
        yz = rng.uniform([-.065, -.015], [.065, .015], (800, 2))
        yz = yz[yz[:, 1] + .3 * yz[:, 0] > .001]
        xyz = np.column_stack((np.ones(len(yz)), yz))
        axis = np.array([-1., 0., 0.])
        fit, status = fit_patch(xyz, np.array([1., 0., 0.]), axis, .075)
        self.assertIsNone(fit)
        self.assertEqual(status, 'target_outside_support')
        self.assertEqual(fit_patch(xyz, np.median(xyz, axis=0), axis, .075)[1], 'supported')

    def test_round_observed_patch_keeps_unobserved_corners_raw(self):
        rng = np.random.default_rng(177)
        model = SurfaceMap(max_patches=10, patches_per_frame=10, fits_per_frame=4)
        def disk(_):
            yz = rng.uniform(-.052, .052, (1600, 2))
            yz = yz[np.linalg.norm(yz, axis=1) < .052] + .06
            return np.column_stack((1.26 + rng.normal(0, .0007, len(yz)), yz)).astype(np.float32)
        observe(model, disk)
        frozen = model.freeze('test')
        self.assertEqual(frozen.constraint([1.261, .06, .06])['status'], 'ok')
        theta = np.linspace(0, 2*np.pi, 128, endpoint=False)
        yz = .06 + .054 * np.column_stack((np.cos(theta), np.sin(theta)))
        outside = np.column_stack((np.full(len(yz), 1.261), yz))
        self.assertTrue(all(frozen.constraint(p)['status'] == 'unsupported' for p in outside))
        raw, changed = next(frozen([outside]))
        self.assertFalse(changed.any())
        np.testing.assert_array_equal(raw, outside)

    def test_unmarked_plane_improves_heldout_points_without_changing_count(self):
        rng = np.random.default_rng(13)
        model = SurfaceMap(max_patches=96, patches_per_frame=96, fits_per_frame=16)
        observe(model, lambda _: plane(rng))
        frozen = model.freeze('test')
        self.assertGreater(frozen.model_count, 5)
        self.assertNotIn('quadratic', frozen.kinds)
        fresh = plane(rng, 5000)
        result, changed = next(frozen([fresh]))
        self.assertEqual(result.shape, fresh.shape)
        self.assertGreater(np.mean(changed), .65)
        self.assertLess(np.percentile(abs(result[changed, 0]-1.26), 95), .003)
        self.assertLess(np.std(result[changed, 0]), np.std(fresh[changed, 0])*.35)
        self.assertLessEqual(np.max(np.linalg.norm(result-fresh, axis=1)), .008001)
        np.testing.assert_array_equal(result[~changed], fresh[~changed])
        self.assertLessEqual(model.summary()['support_bytes'], 96*12*96*12)

    def test_one_frame_or_repeated_time_cannot_train_model(self):
        rng = np.random.default_rng(4)
        model = SurfaceMap()
        points = plane(rng)
        first = model.observe('a', 1_000_000_000, points, [0, 0, 0])
        for _ in range(20):
            report = model.observe('a', 1_000_000_000, points, [0, 0, 0])
            self.assertEqual(report['status'], 'duplicate_or_old')
        self.assertEqual(model.freeze('a').model_count, 0)
        self.assertEqual(first['support_bytes'], model.summary()['support_bytes'])

    def test_observation_conflict_revokes_old_estimate_and_freeze_is_immutable(self):
        rng = np.random.default_rng(15)
        model = SurfaceMap(max_patches=96, patches_per_frame=96, fits_per_frame=16)
        observe(model, lambda _: plane(rng))
        frozen = model.freeze('test')
        raw = plane(rng, 800)
        before = list(frozen([raw]))
        report = model.observe('test', 30_000_000_000, plane(rng, x=1.29), [0, 0, .3])
        self.assertGreater(report['revoked_patches'], 0)
        after = list(frozen([raw]))
        np.testing.assert_array_equal(before[0][0], after[0][0])
        self.assertLess(model.freeze('test').model_count, frozen.model_count)
        self.assertEqual(model.freeze('other_session').model_count, 0)
        model.observe('other_session', 1, raw, [0, 0, 0])
        self.assertEqual(model.freeze('other_session').model_count, 0)

    def test_parallel_separate_layers_remain_raw(self):
        rng = np.random.default_rng(17)
        model = SurfaceMap(max_patches=96, patches_per_frame=96, fits_per_frame=16)
        def layers(_):
            p = plane(rng, noise=.0008)
            p[::2, 0] -= .009
            p[1::2, 0] += .009
            return p
        observe(model, layers)
        raw = layers(0)
        result, changed = next(model.freeze('test')([raw]))
        self.assertLess(np.mean(changed), .02)
        np.testing.assert_array_equal(result[~changed], raw[~changed])

    def test_tight_curve_does_not_become_flat(self):
        rng = np.random.default_rng(3)
        model = SurfaceMap(max_patches=96, patches_per_frame=96, fits_per_frame=16)
        def cylinder(_):
            a = rng.uniform(0, 2*np.pi, 1400)
            return np.column_stack((1.26+.038*np.cos(a), .3+.038*np.sin(a), rng.uniform(.1, .5, len(a)))).astype(np.float32)
        observe(model, cylinder)
        raw = cylinder(0)
        result, changed = next(model.freeze('test')([raw]))
        self.assertLess(np.mean(changed), .01)
        np.testing.assert_array_equal(result[~changed], raw[~changed])

    def test_known_cylinder_uses_repeated_quadratic_shape_and_improves_radial_error(self):
        rng = np.random.default_rng(21)
        model = SurfaceMap(max_patches=96, patches_per_frame=96, fits_per_frame=16)
        def cylinder(n=2000):
            y, z = rng.uniform(.12, .48, n), rng.uniform(.02, .58, n)
            x = 1.01+np.sqrt(.25**2-(y-.3)**2)+rng.normal(0, .002, n)
            return np.column_stack((x, y, z)).astype(np.float32)
        observe(model, lambda _: cylinder(), frames=36)
        frozen = model.freeze('test')
        self.assertIn('quadratic', frozen.kinds)
        raw = cylinder(6000)
        output, changed = next(frozen([raw]))
        self.assertGreater(changed.mean(), .7)
        radial = lambda p: np.sqrt((p[:, 0]-1.01)**2+(p[:, 1]-.3)**2)-.25
        before, after = radial(raw[changed]), radial(output[changed])
        self.assertLess(np.percentile(abs(after), 95), .001)
        self.assertLess(np.std(after), np.std(before)*.35)
        # The coordinate helper and renderer use the same frozen surface constraint.
        point = raw[np.flatnonzero(changed)[0]].astype(float)
        constraint = frozen.constraint(point)
        self.assertEqual(constraint['status'], 'ok')
        self.assertEqual(constraint['version'], frozen.version)
        direction = np.asarray(constraint['normal'])
        along_old = frozen.constraint(point, direction)
        self.assertEqual(along_old['status'], 'ok')
        shift = np.asarray(along_old['position_m'])-point
        np.testing.assert_allclose(np.cross(shift, direction), [0, 0, 0], atol=1e-10)
        self.assertLessEqual(abs(along_old['normal_shift_m']), .008)
        self.assertEqual(frozen.constraint([99, 99, 99])['status'], 'unsupported')

    def test_step_edge_keeps_unresolved_positions(self):
        rng = np.random.default_rng(19)
        model = SurfaceMap(max_patches=96, patches_per_frame=96, fits_per_frame=16)
        def step(_):
            p = plane(rng, noise=.001)
            p[p[:, 1] > .3, 0] += .015
            return p
        observe(model, step)
        raw = step(0)
        result, corrected = next(model.freeze('test')([raw]))
        edge = abs(raw[:, 1]-.3) < .04
        self.assertLess(np.mean(corrected[edge]), .01)
        np.testing.assert_array_equal(result[edge], raw[edge])

    def test_scheduler_and_memory_are_bounded(self):
        rng = np.random.default_rng(8)
        model = SurfaceMap(max_patches=10, patches_per_frame=12, fits_per_frame=2)
        for index in range(12):
            report = model.observe('a', 1_000_000_000+index*600_000_000, plane(rng, 6000), [0, 0, .3])
            self.assertLessEqual(report['retained_patches'], 10)
            self.assertLessEqual(report['updated_patches'], 12)
            self.assertLessEqual(report['fitted_patches'], 2)
        self.assertLessEqual(report['support_bytes'], 10*12*96*12)

    def test_renderer_reports_corrected_pixel_without_using_raw_coordinate(self):
        snapshot = dict(frame='map', session='a', revision='1', pose_ns='1', fresh=True,
                        base=dict(position=[0, 0, 0], orientation=[0, 0, 0, 1]),
                        cloud_complete=True, cloud_point_count=1)
        renderer = TaskViews()
        xyz = np.array([[1.25, 0., 0.]], np.float32)
        meta, _ = renderer.render(dict(view='base_forward', width=65, height=65, body=False), snapshot,
                                  [(xyz, np.array([True]))], [])
        hit = renderer.sample(meta['view_ref'], [[32, 32]])['samples'][0]
        self.assertEqual(hit['position_m'], [1.25, 0., 0.])
        self.assertEqual(hit['position_basis'], 'bounded_surface_estimate')
        self.assertEqual(meta['refined_points'], 1)


if __name__ == '__main__':
    unittest.main()
