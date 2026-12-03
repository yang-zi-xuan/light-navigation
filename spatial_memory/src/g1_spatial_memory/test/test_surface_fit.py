"""Plane fit acceptance and conservative rejection over actual MCP-shaped points."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from surface_fit import fit_region_plane


def region(xyz, truncated=False):
    return dict(status='ok', frame='test_palm', truncated=truncated,
                points=[dict(position=dict(zip('xyz', map(float, p))), last_evidence='hit') for p in xyz])


def grid():
    return [(x*.025, y*.025, .7+.5*x*.025-.25*y*.025) for x in range(-2,3) for y in range(-2,3)]


class PlaneTests(unittest.TestCase):
    def test_rotated_plane_and_sample_scope(self):
        xyz = grid()
        r = fit_region_plane(region(xyz, truncated=True))
        self.assertEqual(r['status'], 'ok', r)
        self.assertEqual(r['scope'], 'returned_samples_only')
        self.assertTrue(r['query_truncated'])
        self.assertEqual(r['frame'], 'test_palm')
        np.testing.assert_allclose(r['center_m'], [0,0,.7], atol=1e-9)
        normal = np.array([-.5,.25,1.])
        np.testing.assert_allclose(r['normal_xyz'], normal/np.linalg.norm(normal), atol=1e-9)
        self.assertEqual(r['support_count'], len(xyz))
        self.assertLess(r['rms_residual_m'], 1e-9)
        self.assertGreater(min(r['in_plane_spans_m']), .06)

    def test_no_estimate_for_ambiguous_or_degenerate_geometry(self):
        corners = [(x*.025, y*.025, 0.) for x in range(5) for y in range(5)]
        corners += [(0., y*.025, z*.025) for y in range(5) for z in range(1,5)]
        layers = [(x*.025,y*.025,z) for x in range(5) for y in range(5) for z in (0.,.004)]
        fixtures = {
            'too_few': grid()[:5],
            'one_centimetre': [(x*.0005,y*.0005,1.) for x in range(10) for y in range(10)],
            'thin_strip': [(x*.02,y*.002,0.) for x in range(15) for y in (-1,0,1)],
            'line': [(i*.025,i*.025,0.) for i in range(24)],
            'two_lines': [(x*.025,y,0.) for x in range(12) for y in (-.1,.1)],
            'corner': corners,
            'shallow_crease': [(x*.0125,y*.02,abs(x*.0125)*math.tan(math.radians(9)))
                               for x in range(-4,5) for y in range(-3,4)],
            'parallel_layers': layers,
            'over_budget': grid()*6,
        }
        for name, coords in fixtures.items():
            with self.subTest(name=name):
                fit = fit_region_plane(region(coords))
                self.assertEqual(fit['status'], 'undetermined', fit)
                self.assertNotIn('normal_xyz', fit)

    def test_cell_weighting_rejects_density_dominance(self):
        coords = grid() + [(.003,.003,.77)]*60
        self.assertEqual(fit_region_plane(region(coords))['status'],'undetermined')
        observed = region(grid())
        observed['points'][0]['last_evidence'] = 'passes'
        result = fit_region_plane(observed)
        self.assertEqual(result['status'],'ok',result)
        self.assertEqual(result['support_count'],24)
        self.assertEqual(result['sample_count'],25)

    def test_plane_noise_and_ineligible_queries(self):
        coords = [(x,y,z+.0006*math.cos(89*x+17*y)) for x,y,z in grid()]
        r = fit_region_plane(region(coords))
        self.assertEqual(r['status'],'ok',r)
        self.assertGreater(r['max_abs_residual_m'],0)
        response = region(grid())
        response['status'] = 'frame_unavailable'
        self.assertEqual(fit_region_plane(response)['reason'],'region_unavailable')


if __name__ == '__main__':
    unittest.main()
