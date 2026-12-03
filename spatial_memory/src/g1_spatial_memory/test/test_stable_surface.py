"""Verify original-coordinate selection and conservative fallbacks under scene changes."""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from stable_surface import build_surface_layers, region_layers, STABLE, TRAINING


class SurfaceLayerTests(unittest.TestCase):
    def sample(self,kind):
        rng=np.random.default_rng(191)
        times=np.repeat(np.arange(24),240)
        xy=rng.uniform(-.14,.14,(len(times),2))
        height=rng.normal(0,.003,len(times))
        if kind=='layers':
            height+=rng.choice([-.012,.012],len(times))
        elif kind=='motion':
            height[times>=16]+=.023
        elif kind=='curve':
            height+=(xy[:,0]**2+xy[:,1]**2)/2.
        return np.column_stack((xy,height)),times

    def test_disjoint_estimation_and_measured_representatives(self):
        for kind in ['plane','curve']:
            xyz, times=self.sample(kind)
            labels, info=build_surface_layers(xyz,times)
            selected=xyz[labels==STABLE]
            self.assertGreater(len(selected),80,kind)
            self.assertTrue(np.all(labels[times<16]==TRAINING))
            expected=0 if kind=='plane' else (selected[:,0]**2+selected[:,1]**2)/2.
            error=selected[:,2]-expected
            self.assertLess(np.diff(np.percentile(error,[5,95]))[0],.005)
            self.assertGreater(len(np.unique(error)),70)
            self.assertEqual(info['first_evaluation_frame'],16)

    def test_motion_layers_and_time_support(self):
        for kind in ['layers','motion']:
            xyz,t=self.sample(kind)
            labels,_=build_surface_layers(xyz,t)
            self.assertFalse(np.any(labels==STABLE),kind)
        labels,stats=build_surface_layers(xyz,np.zeros(len(t),dtype=int))
        self.assertFalse(np.any(labels==STABLE))
        self.assertEqual(stats['unsupported_reason'],'insufficient_independent_frames')

    def test_input_contract(self):
        self.assertEqual(region_layers({'status':'no_valid_pose'},20)['status'],'undetermined')
        with self.assertRaises(ValueError):
            build_surface_layers(np.array([[float('nan'),0,0]]),np.array([1]))


if __name__=='__main__':
    unittest.main()
