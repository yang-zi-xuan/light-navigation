"""Bounded read-only regional queries over an explicitly bound historical LIO recording."""
import hashlib
import json
import os
from pathlib import Path
import tempfile
import numpy as np


DTYPE = np.dtype([('xyz','<f4',(3,)),('source','<u4'),('frame','<u4'),('role','u1')])
ROLES = ('unresolved','stable','outside_band','training')
TILE_M = .20


def checksum(stream):
    digest=hashlib.sha256()
    while True:
        block=stream.read(256*1024)
        if not block:
            return digest.hexdigest()
        digest.update(block)


class SurfaceCheckpoint:
    def __init__(self, manifest):
        self.root = Path(manifest).parent
        if os.path.getsize(manifest)>2*1024*1024:
            raise ValueError('checkpoint manifest exceeds limit')
        with open(manifest,encoding='utf8') as f:
            m=json.load(f)
        if (m['version']!=1 or m['frame']!='map' or m['tile_m']!=TILE_M or
                type(m['session']) is not str or not m['session'].isdecimal() or not 0<int(m['session'])<2**64):
            raise ValueError('invalid checkpoint coordinate frame or session')
        self.cells=np.asarray(m['cells'],dtype=np.int64)
        if self.cells.ndim!=2 or self.cells.shape[1]!=4 or len(self.cells)>32768 or np.any(self.cells[:,3]<=0):
            raise ValueError('invalid checkpoint tile index')
        self.counts=self.cells[:,3]
        self.offsets=np.r_[0,np.cumsum(self.counts,dtype=np.int64)]
        self.stamps=[int(s) for s in m['stamp_ns']]
        if (not self.stamps or self.stamps[0]<=0 or any(i>=j for i,j in zip(self.stamps,self.stamps[1:])) or
                not 0<int(self.offsets[-1])<=8388608 or int(self.offsets[-1])!=m['points']):
            raise ValueError('invalid checkpoint count or chronology')
        self.path=self.root/'points.bin'
        with self.path.open('rb') as f:
            st=os.fstat(f.fileno())
            if st.st_size!=m['points']*DTYPE.itemsize or checksum(f)!=m['points_sha256']:
                raise ValueError('checkpoint payload integrity failure')
            self.file_identity=self.identity(st)
        self.info=dict(session=m['session'],frame='map',source='historical_surface_checkpoint',fresh=False,
                       observation_start_ns=str(self.stamps[0]),observation_end_ns=str(self.stamps[-1]),
                       recorded_cloud=m['cloud_topic'],recording_sha256=m['source_sha256'],
                       checkpoint_sha256=m['points_sha256'],source_publisher_gid=m['publisher_gid'],
                       visibility_now='unknown',position_basis='original_registered_xyz')
        self.scan_rows = None
        if 'native_capture' in m:
            native = m['native_capture']
            count = native['recording_points']
            if type(count) is not int or not 1 <= count <= 400000:
                raise ValueError('invalid capture row count')
            with (self.root/'scan_rows.bin').open('rb') as index:
                if (os.fstat(index.fileno()).st_size != 4 * count or
                        checksum(index) != native['scan_rows_sha256']):
                    raise ValueError('capture scan row index integrity failure')
                index.seek(0)
                self.scan_rows = np.fromfile(index, dtype='<u4', count=count)
            self.info.update(native_capture_sha256=native['sha256'], publishers=native['publishers'],
                             original_file_rechecked=native['original_file_rechecked'])

    @staticmethod
    def identity(st):
        return (st.st_dev,st.st_ino,st.st_size,st.st_mtime_ns)

    def query(self, scene, args):
        result=dict(self.info,points=[],status='current_session_unavailable')
        if args.get('expected_session',self.info['session'])!=self.info['session']:
            return dict(result,status='checkpoint_session_mismatch')
        if not scene.get('session') or str(scene['session'])=='0' or scene.get('frame')!='map':
            return result
        if str(scene['session'])!=self.info['session']:
            return dict(result,status='map_session_changed',current_session=str(scene['session']))
        result.update(self._read_box(args), current_map_fresh=bool(scene.get('fresh')))
        return result

    def query_archive(self, args):
        """Read the named recording only. There is no observation of the current ROS session."""
        result = dict(self.info, points=[], session_scope='archive_only', live_session_verified=False)
        if args.get('expected_session', self.info['session']) != self.info['session']:
            return dict(result, status='checkpoint_session_mismatch')
        result.update(self._read_box(args))
        return result

    def _read_box(self, args):
        center=np.asarray(args['center'],dtype=float);half=np.asarray(args['half_extent'],dtype=float)
        if (center.shape!=(3,) or half.shape!=(3,) or not np.isfinite(center).all() or not np.isfinite(half).all()
                or np.any(half<=0) or np.any(half>12) or np.max(abs(center))>=8192):
            raise ValueError('invalid checkpoint map box')
        low,high=center-half,center+half
        cells=self.cells[:,:3]
        touched=np.flatnonzero(((cells>=np.floor(low/TILE_M)) & (cells<=np.floor(high/TILE_M))).all(axis=1))
        limit=args.get('limit',24)
        if type(limit)!=int or not 1<=limit<=128:
            raise ValueError('invalid checkpoint limit')
        searched=np.zeros(4,dtype=np.int64)
        chosen=np.empty(0,dtype=DTYPE)
        keys=np.empty(0,dtype=np.uint64)
        raw=args.get('include_all_classes',False)
        with self.path.open('rb') as f:
            if self.identity(os.fstat(f.fileno()))!=self.file_identity:
                raise ValueError('checkpoint payload changed')
            for i in touched:
                f.seek(int(self.offsets[i])*DTYPE.itemsize)
                remain=int(self.counts[i])
                while remain:
                    count=min(8192,remain)
                    rows=np.fromfile(f,dtype=DTYPE,count=count)
                    if len(rows)!=count:
                        raise ValueError('truncated checkpoint tile')
                    remain-=count
                    in_box=((rows['xyz']>=low) & (rows['xyz']<=high)).all(axis=1)
                    rows=rows[in_box]
                    if not len(rows):
                        continue
                    if rows['role'].max()>3 or rows['frame'].max()>=len(self.stamps):
                        raise ValueError('invalid checkpoint row')
                    searched+=np.bincount(rows['role'],minlength=4)
                    if not raw:
                        rows=rows[rows['role']==1]
                    # A reproducible priority per original row avoids a preference
                    # for early scans or the first occupied tiles in the box.
                    priority=rows['source'].astype(np.uint64)*np.uint64(11400714819323198485)
                    chosen=np.concatenate((chosen,rows))
                    keys=np.concatenate((keys,priority))
                    if len(keys)>limit:
                        pick=np.argpartition(keys,limit-1)[:limit]
                        keys,chosen=keys[pick],chosen[pick]
        chosen=np.sort(chosen,order='source')
        result=dict(status='ok' if len(chosen) else ('no_stable_samples' if searched.sum() else 'no_recorded_samples'),
                      class_counts={k:int(v) for k,v in zip(ROLES,searched)},inspected_tiles=len(touched),
                      returned_role='all' if raw else 'stable',truncated=int(searched.sum() if raw else searched[1])>limit,
                      center_m=center.tolist(),half_extent_m=half.tolist())
        result['points']=[dict(source_index=int(r['source']),source_frame=int(r['frame']),
                               observed_ns=str(self.stamps[r['frame']]),role=ROLES[r['role']],
                               xyz_m=r['xyz'].tolist()) for r in chosen]
        if self.scan_rows is not None:
            for point in result['points']:
                point['source_scan_index'] = int(self.scan_rows[point['source_index']])
        return result


def configured_checkpoint(reader,args):
    location=os.getenv('G1_SURFACE_CHECKPOINT_MANIFEST','')
    if not location:
        return dict(status='checkpoint_unconfigured',source='historical_surface_checkpoint',fresh=False,points=[])
    try:
        if getattr(reader,'checkpoint_location',None)!=location:
            reader.checkpoint=SurfaceCheckpoint(location)
            reader.checkpoint_location=location
        scene=reader.call_ros('get_scene_overview',dict(limit=1))
        return reader.checkpoint.query(scene,args)
    except (ValueError,OSError,KeyError,TypeError,OverflowError) as error:
        return dict(status='checkpoint_unavailable',reason=str(error),source='historical_surface_checkpoint',
                    fresh=False,points=[])


def native_provenance(recording, original, meta, rows, session):
    """Verify every archived row against a converted, session-bound native acquisition."""
    from convert_region_capture import TOPICS, read_capture

    with recording.open('rb') as stream:
        digest = checksum(stream)
        if digest != meta['source_sha256']:
            raise ValueError('recording SHA-256 differs from classification report')
        stream.seek(0)
        with np.load(stream, allow_pickle=False) as data:
            header = json.loads(data['capture_metadata_json'].item())
            xyz, indices = data['xyz'], data['scan_index']
            offsets, stamps, widths = data['offsets'], data['stamp_ns'], data['source_cloud_width']
            recorded_session = data['session'].item()
            box = data['box_m']
            if original is not None:
                parsed = read_capture(original)
                # The converter has already checked source-row order, frame bounds,
                # timing and pose. Compare every column, including the original byte hash.
                if (json.loads(parsed['capture_metadata_json'].item()) != header or
                        any(not np.array_equal(data[key], parsed[key]) for key in parsed
                            if key != 'capture_metadata_json')):
                    raise ValueError('original native capture differs from converted recording')
    pubs = header['publishers']
    native_hash = header['source_sha256']
    if (header['format'] != 'G1ROI1' or header['frame'] != 'map' or
            recorded_session != session or header['session'] != session or
            [p['topic'] for p in pubs] != TOPICS or
            len({(p['node'], p['namespace']) for p in pubs[:3]}) != 1 or
            not isinstance(native_hash, str) or len(native_hash) != 64 or
            len(bytes.fromhex(native_hash)) != 32):
        raise ValueError('invalid native capture session, map frame, sources or digest')
    for pub in pubs:
        identifiers = [pub['gid']]
        if 'message_writer' in pub:
            identifiers.append(pub['message_writer'])
        if (not pub['node'] or not pub['namespace'] or
                any(len(bytes.fromhex(gid)) not in (16,24) or not any(bytes.fromhex(gid))
                    for gid in identifiers)):
            raise ValueError('invalid native source endpoint')
    n = len(xyz)
    if (xyz.dtype != np.dtype('<f4') or xyz.shape != (n,3) or not np.isfinite(xyz).all() or
            not 0 < n <= header['max_points'] <= 400000 or
            box.shape != (6,) or not np.array_equal(box, header['box_m']) or
            not np.isfinite(box).all() or (box[:3] >= box[3:]).any() or
            (xyz < box[:3]).any() or (xyz > box[3:]).any() or
            stamps.dtype.kind not in 'iu' or stamps.shape != (header['frames'],) or
            not 9 <= len(stamps) <= 1200 or stamps[0] <= 0 or
            np.any(stamps[1:] <= stamps[:-1]) or np.any(np.diff(stamps.astype('int64')) > 10**9) or
            stamps.astype(str).tolist() != meta['source_stamps_ns'] or
            offsets.dtype.kind not in 'iu' or offsets.shape != (len(stamps)+1,) or
            offsets[0] != 0 or offsets[-1] != n or np.any(offsets[:-1] > offsets[1:]) or
            indices.dtype != np.dtype('<u4') or indices.shape != (n,) or
            widths.dtype != np.dtype('<u4') or widths.shape != stamps.shape or np.any(widths > 90000)):
        raise ValueError('invalid capture timing, dimensions, coordinates or source arrays')
    for first, last, width in zip(offsets[:-1], offsets[1:], widths):
        frame_rows = indices[first:last]
        if len(frame_rows) and (frame_rows[-1] >= width or np.any(frame_rows[:-1] >= frame_rows[1:])):
            raise ValueError('invalid original ROS scan row')
    source = rows['source']
    selected = np.arange(n, dtype='<u4')
    if meta['box'] is not None:
        selection = np.asarray(meta['box'],dtype=float)
        if (selection.shape != (6,) or not np.isfinite(selection).all() or
                np.any(selection[:3] >= selection[3:])):
            raise ValueError('invalid classification selection box')
        selected = selected[((xyz >= selection[:3]) & (xyz <= selection[3:])).all(axis=1)]
    if (not np.array_equal(np.sort(source), selected) or
            not np.array_equal(np.searchsorted(offsets[1:], source, side='right'), rows['frame']) or
            not np.array_equal(xyz[source].view('<u4'), rows['xyz'].view('<u4'))):
        raise ValueError('classified PCD differs from original XYZ, frame or selected source rows')
    native = dict(sha256=native_hash, recording_points=n, publishers=pubs,
                  original_file_rechecked=original is not None)
    return dict(sha256=digest,source=pubs[0]), native, indices


def package(pcd, report, session, destination, recording=None, original=None):
    """Prepare immutable new directory before setting its explicit runtime binding."""
    with pcd.open('rb') as f:
        header=[]
        while True:
            line=f.readline(256)
            if not line or len(header)>20 or len(line)>=256:
                raise ValueError('invalid PCD header')
            header.append(line.decode('ascii').strip())
            if header[-1]=='DATA binary':break
        required=('FIELDS x y z source_index frame role','SIZE 4 4 4 4 4 1','TYPE F F F U U U',
                  'COUNT 1 1 1 1 1 1')
        if not all(line in header for line in required):
            raise ValueError('unsupported PCD schema')
        if (os.fstat(f.fileno()).st_size-f.tell()) % DTYPE.itemsize:
            raise ValueError('incomplete trailing PCD row')
        rows=np.fromfile(f,dtype=DTYPE)
        if f'POINTS {len(rows)}' not in header or not len(rows):
            raise ValueError('PCD count mismatch')
    meta=json.loads(report.read_text(encoding='utf8'))
    if any(int(np.count_nonzero(rows['role']==i))!=meta['class_counts'].get(name,0)
           for i,name in enumerate(ROLES)):
        raise ValueError('PCD class counts differ from classification report')
    if (not np.isfinite(rows['xyz']).all() or rows['role'].max()>3 or
            len(np.unique(rows['source']))!=len(rows) or rows['frame'].max()>=len(meta['source_stamps_ns'])):
        raise ValueError('invalid source row')
    native = scan_rows = None
    if recording is not None or ('source_sha256' in meta and 'sources' not in meta):
        recording = Path(recording if recording is not None else meta['source'])
        source, native, scan_rows = native_provenance(recording, original, meta, rows, session)
    elif original is not None:
        raise ValueError('original native capture requires a converted recording')
    else:
        source = meta['sources'][-1]
    xyz=rows['xyz'].astype(float)
    cells=np.floor(xyz/TILE_M).astype(np.int32)
    order=np.lexsort((cells[:,2],cells[:,1],cells[:,0]))
    unique,counts=np.unique(cells[order],axis=0,return_counts=True)
    destination.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as staging:
        stage=Path(staging)
        rows[order].tofile(stage/'points.bin')
        with (stage/'points.bin').open('rb') as f:
            binary_hash=checksum(f)
        manifest=dict(version=1,tile_m=TILE_M,frame='map',session=session,stamp_ns=meta['source_stamps_ns'],
                      points=len(rows),points_sha256=binary_hash,source_sha256=source['sha256'],
                      cloud_topic=source['source']['topic'],publisher_gid=source['source']['gid'],
                      cells=np.column_stack((unique,counts)).tolist())
        if native is not None:
            scan_rows.tofile(stage/'scan_rows.bin')
            with (stage/'scan_rows.bin').open('rb') as index:
                native['scan_rows_sha256']=checksum(index)
            manifest['native_capture']=native
        manifest_path=stage/'manifest.json'
        manifest_path.write_text(json.dumps(manifest,separators=(',',':')),encoding='utf8')
        SurfaceCheckpoint(manifest_path)
        # Reserve a new directory exclusively. Publish the manifest last so a
        # concurrent reader cannot open a partially installed checkpoint.
        destination.mkdir()
        moved=[]
        try:
            for payload in sorted(stage.glob('*.bin'))+[manifest_path]:
                target=destination/payload.name
                payload.replace(target)
                moved.append(target)
        except OSError:
            for path in moved:
                path.unlink()
            destination.rmdir()
            raise
    return manifest


if __name__=='__main__':
    import argparse
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('pcd',type=Path);a.add_argument('report',type=Path)
    a.add_argument('session',help='map session verified for the recording');a.add_argument('destination',type=Path)
    a.add_argument('--recording',type=Path,help='converted native NPZ; defaults to path in single-recording report')
    a.add_argument('--native-capture',type=Path,help='also re-read original G1ROI1 bytes and compare every converted column')
    args=a.parse_args()
    m=package(args.pcd,args.report,args.session,args.destination,args.recording,args.native_capture)
    print(m['points'],len(m['cells']),m['points_sha256'])
