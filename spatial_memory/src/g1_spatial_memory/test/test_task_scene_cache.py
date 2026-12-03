"""A render must see stable original coordinates even if a slot is overwritten mid-render."""
import sys
import time
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from task_scene_cache import SceneMirror


def block(slot_ids, points):
    return np.asarray(points,'<f4').tobytes() + np.asarray(slot_ids,'<u2').tobytes()


def delta(slot_ids, points):
    return np.asarray(slot_ids,'<u4').tobytes() + np.asarray(points,'<f4').tobytes()


class MirrorTest(unittest.TestCase):
    def setUp(self):
        self.m = SceneMirror(None)
        self.m.update_directory(dict(session='9',status='ok',fresh=True,allocated_slots=8,delta_head='8'))
        self.h = {'X-Spatial-Session':'9','X-Spatial-Slots':'8','X-Spatial-Chunk':'0',
                  'X-Spatial-Offsets':'u16','X-Spatial-Delta-Head':'8'}
        self.m.apply_block(0,self.h,block([1,7],[[1,2,3],[4,5,6]]))
        self.m.boot_checked = True
        self.m.caught_up_at = time.monotonic()

    def test_immutable_view_delta_reuse_and_removal(self):
        snap, frozen, status = self.m.freeze(True)
        self.assertEqual((status,snap['cloud_point_count']),('ready',2))
        h = dict(self.h, **{'X-Spatial-Delta-Status':'ok','X-Spatial-Delta-Next':'11','X-Spatial-Delta-Head':'11'})
        self.m.apply_delta(8,h,delta([0x80000001,4,7],[[0,0,0],[7,8,9],[3,4,5]]))
        np.testing.assert_equal(next(frozen),[[1,2,3],[4,5,6]])
        snap, newer, _ = self.m.freeze(True)
        self.assertEqual(snap['cloud_point_count'],2)
        np.testing.assert_equal(next(newer),[[7,8,9],[3,4,5]])

    def test_gap_and_session_invalidate(self):
        self.m.apply_delta(8, dict(self.h, **{'X-Spatial-Delta-Status':'history_gap'}), b'')
        self.assertEqual(self.m.freeze(True)[2],'upstream_unavailable')
        self.m.update_directory(dict(session='10',fresh=True,allocated_slots=8,delta_head='12'))
        self.assertFalse(self.m.freeze(True)[0]['cloud_complete'])

    def test_ignore_page_preceding_chunk_baseline(self):
        self.m.apply_delta(6,dict(self.h, **{'X-Spatial-Delta-Status':'ok','X-Spatial-Delta-Next':'8'}),
                           delta([1], [[80,81,82]]))
        np.testing.assert_equal(next(self.m.freeze(True)[1]),[[1,2,3],[4,5,6]])

    def test_advancing_directory_cannot_revalidate_stalled_geometry(self):
        self.m.caught_up_at -= 3
        self.m.update_directory(dict(session='9',fresh=True,allocated_slots=8,delta_head='20'))
        snapshot, chunks, status = self.m.freeze(True)
        self.assertEqual(status,'loading')
        self.assertEqual(snapshot['delta_lag'],12)
        self.assertEqual(list(chunks),[])

    def test_reject_duplicate_indices_and_wrong_session(self):
        with self.assertRaises(ValueError):
            self.m.apply_block(0,self.h,block([1,1],[[1,1,1],[2,2,2]]))
        with self.assertRaises(ValueError):
            self.m.apply_block(0,dict(self.h, **{'X-Spatial-Session':'5'}),b'')


if __name__=='__main__':
    unittest.main()

