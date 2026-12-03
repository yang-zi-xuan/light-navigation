from pathlib import Path
import json
import hashlib
import sys
import tempfile
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from stable_surface import write_pcd
from surface_checkpoint import SurfaceCheckpoint, package
from convert_region_capture import TOPICS, POINT, SCAN, convert


class CheckpointTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        root=Path(self.temp.name)
        self.xyz=np.array([[.2,.5,0],[.23,.5,0],[.25,.5,0],[.6,.5,0]],dtype='<f4')
        write_pcd(root/'p.pcd',self.xyz,np.arange(4),np.arange(4),np.array([1,0,2,1]))
        meta=dict(class_counts={'unresolved':1,'stable':2,'outside_band':1},source_stamps_ns=['100','101','102','103'],
                  sources=[dict(sha256='a'*64,source=dict(topic='/cloud_registered',gid='123'))])
        (root/'r.json').write_text(json.dumps(meta))
        self.dest=root/'test'
        package(root/'p.pcd',root/'r.json','1234',self.dest)
        self.archive=SurfaceCheckpoint(self.dest/'manifest.json')
        self.scene=dict(session='1234',frame='map',fresh=True)
        self.request=dict(center=[.225,.5,0],half_extent=[.04,.1,.1])

    def test_source_references_counts_and_session(self):
        result=self.archive.query(self.scene,self.request)
        self.assertEqual(result['status'],'ok')
        self.assertFalse(result['fresh'])
        self.assertEqual(result['visibility_now'],'unknown')
        self.assertEqual(result['class_counts'],dict(stable=1,outside_band=1,unresolved=1,training=0))
        self.assertEqual(result['points'][0]['source_index'],0)
        self.assertEqual(result['points'][0]['observed_ns'],'100')
        self.assertEqual(result['points'][0]['xyz_m'],self.xyz[0].tolist())
        all_rows=self.archive.query(self.scene,dict(self.request,include_all_classes=True,limit=2))
        self.assertTrue(all_rows['truncated'])
        self.assertEqual(len(all_rows['points']),2)
        self.assertEqual(self.archive.query(dict(self.scene,session='55'),self.request)['status'],'map_session_changed')
        self.assertEqual(self.archive.query(self.scene,dict(self.request,expected_session='55'))['status'],'checkpoint_session_mismatch')
        self.assertEqual(self.archive.query({},self.request)['status'],'current_session_unavailable')
        empty=self.archive.query(self.scene,dict(self.request,center=[3,0,0]))
        self.assertEqual(empty['status'],'no_recorded_samples')
        empty=self.archive.query(self.scene,dict(center=[.23,.5,0],half_extent=[.001,.1,.1]))
        self.assertEqual(empty['status'],'no_stable_samples')

    def test_changed_or_corrupt_payload(self):
        with (self.dest/'points.bin').open('ab') as f:f.write(b'x')
        with self.assertRaises(ValueError):
            self.archive.query(self.scene,self.request)
        with self.assertRaises(ValueError):
            SurfaceCheckpoint(self.dest/'manifest.json')

    def test_workstation_archive_and_live_session_are_distinct(self):
        archived = self.archive.query_archive(self.request)
        self.assertEqual(archived['status'], 'ok')
        self.assertEqual(archived['points'], self.archive.query(self.scene,self.request)['points'])
        self.assertEqual(archived['session_scope'], 'archive_only')
        self.assertFalse(archived['fresh'])
        self.assertFalse(archived['live_session_verified'])
        self.assertEqual(archived['visibility_now'], 'unknown')
        self.assertNotIn('current_map_fresh', archived)
        wrong = self.archive.query_archive(dict(self.request,expected_session='2'))
        self.assertEqual(wrong['status'], 'checkpoint_session_mismatch')
        self.assertEqual(wrong['points'], [])
        self.assertEqual(self.archive.query({},self.request)['status'], 'current_session_unavailable')

    def test_converted_native_capture_to_query_and_provenance_failures(self):
        root = self.dest.parent
        original = root/'native.roi'
        recording = root/'capture.npz'
        pubs = [dict(topic=t,node='lio' if i<3 else 'memory',namespace='/',
                     gid=(f'{10+i:02x}')*16,message_writer=(f'{20+i:02x}')*16)
                for i,t in enumerate(TOPICS)]
        header = dict(format='G1ROI1',frame='map',session='1234',box_m=[0,0,-1,1,1,1],
                      max_points=100,frames=9,seconds=3,publishers=pubs)
        with original.open('wb') as f:
            f.write((json.dumps(header)+'\n').encode('ascii'))
            for i in range(9):
                count = 0 if i==1 else 2
                f.write(SCAN.pack(100+i,31,count,0,0,0,0,0,0,1))
                pts=np.zeros(count,dtype=POINT)
                if count:
                    pts['xyz']=[[.21,.5,.001*i],[.8,.5,.001*i]]
                    pts['index']=[7+i,30]
                f.write(pts.tobytes())
        convert(original,recording)
        with np.load(recording,allow_pickle=False) as d:
            # A selected ROI may have holes in source indices and zero-return frames.
            src=np.flatnonzero(d['xyz'][:,0]<.5)[::-1]
            frame=np.searchsorted(d['offsets'][1:],src,side='right')
            xyz=d['xyz'][src].copy()
            stamps=d['stamp_ns'].astype(str).tolist()
        roles=np.ones(len(src),dtype=np.uint8)
        report = root/'native.json'
        meta=dict(class_counts=dict(stable=len(src)),source_stamps_ns=stamps,source=str(recording),
                  source_sha256=hashlib.sha256(recording.read_bytes()).hexdigest(),box=[0,0,-1,.5,1,1])
        report.write_text(json.dumps(meta))
        pcd = root/'native.pcd'
        write_pcd(pcd,xyz,src,frame,roles)
        dest=root/'native-checkpoint'
        m=package(pcd,report,'1234',dest,original=original)
        self.assertEqual(m['native_capture']['sha256'],hashlib.sha256(original.read_bytes()).hexdigest())
        archive=SurfaceCheckpoint(dest/'manifest.json')
        result=archive.query(self.scene,self.request)
        self.assertEqual(result['status'],'ok')
        self.assertEqual(result['publishers'],pubs)
        self.assertTrue(result['original_file_rechecked'])
        self.assertEqual(len(result['points']),len(src))
        for p in result['points']:
            self.assertEqual(p['source_scan_index'],7+p['source_frame'])
            self.assertEqual(p['observed_ns'],stamps[p['source_frame']])
        with self.assertRaises(FileExistsError):
            package(pcd,report,'1234',dest,recording)
        target=root/'bad'
        with self.assertRaisesRegex(ValueError,'session'):
            package(pcd,report,'678',target,recording)
        wrong_frame=frame.copy(); wrong_frame[0]-=1
        write_pcd(pcd,xyz,src,wrong_frame,roles)
        with self.assertRaisesRegex(ValueError,'original XYZ'):
            package(pcd,report,'1234',target)
        wrong_xyz=xyz.copy(); wrong_xyz[0,0]=np.nextafter(wrong_xyz[0,0],np.float32(1.))
        write_pcd(pcd,wrong_xyz,src,frame,roles)
        with self.assertRaisesRegex(ValueError,'original XYZ'):
            package(pcd,report,'1234',target)
        write_pcd(pcd,xyz,src,frame,roles)
        original.write_bytes(original.read_bytes()+b'x')
        with self.assertRaisesRegex(ValueError,'trailing'):
            package(pcd,report,'1234',target,original=original)
        report.write_text(json.dumps(dict(meta,source_sha256='0'*64)))
        with self.assertRaisesRegex(ValueError,'SHA-256'):
            package(pcd,report,'1234',target,recording)
        self.assertFalse(target.exists())
        with (dest/'scan_rows.bin').open('ab') as f:
            f.write(b'x')
        with self.assertRaisesRegex(ValueError,'row index integrity'):
            SurfaceCheckpoint(dest/'manifest.json')


if __name__=='__main__':
    unittest.main()
