"""Build a view-conditioned static surface from repeated registered LiDAR returns.

A fixed spherical sampling grid preserves curved surfaces and sharp changes of
direction. Each result is an actual return with its source frame and index.
Designed for independently observed, nearly stationary keyframes.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np


def ordered_median_indices(group, value):
    order=np.lexsort((value,group))
    groups,first,count=np.unique(group[order],return_index=True,return_counts=True)
    return groups,order[first+(count-1)//2],count


def archive_digest(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def frame_evidence(path, recording, *, archive_sha256=None):
    # Current ROI recordings embed the memory session. Earlier synchronized
    # field archives carry the map frame and publisher in a hash-bound sidecar.
    if 'session' in recording:
        session = str(recording['session'].item())
        if not session.isdecimal() or not 0 < int(session) < 2**64:
            raise ValueError('invalid map session in recording')
        return {'session': session}
    sidecar = path.with_suffix('.json')
    if not sidecar.exists():
        return {}
    report = json.loads(sidecar.read_text(encoding='utf-8'))
    sources = report.get('sources', {})
    if 'reg' in sources:
        source = sources['reg']
        if source.get('topic') != '/cloud_registered' or report.get('layout', {}).get('reg', {}).get('frame') != 'map':
            raise ValueError('archive does not match registered map metadata')
        gid = source.get('gid')
    elif '/cloud_registered' in sources:
        # Earlier field recordings identify the registered stream by topic key.
        entry = sources['/cloud_registered']
        if not isinstance(entry, list) or len(entry) != 2:
            raise ValueError('invalid registered publisher metadata')
        gid = entry[1]
    else:
        return {}
    if (not isinstance(gid, str) or len(gid) not in (32, 48)
            or any(c not in '0123456789abcdefABCDEF' for c in gid) or not any(bytes.fromhex(gid))):
        raise ValueError('invalid registered publisher GID')
    if archive_sha256 is None:
        archive_sha256 = archive_digest(path)
    if archive_sha256 != report.get('sha256'):
        raise ValueError('archive does not match registered map metadata')
    result = {'registered_publisher_gid': gid.lower()}
    # Some earlier recordings also saved body replies tied to scan source
    # timestamps. Discarding a known session here could hide an epoch change.
    if report.get('body_series'):
        stamps = set(recording['stamp_ns'].astype(str))
        sessions = {str(row['session']) for row in report['body_series']
                    if row.get('frame') == 'map' and row.get('status') == 'ok' and str(row.get('pose_ns')) in stamps}
        if len(sessions) > 1:
            raise ValueError('map session changed within recording')
        if sessions:
            session = sessions.pop()
            if not session.isdecimal() or not 0 < int(session) < 2**64:
                raise ValueError('invalid map session in recording')
            result['session'] = session
    return result


def require_common_frame(first, second):
    shared = first.keys() & second.keys()
    if not shared or any(first[key] != second[key] for key in shared):
        raise ValueError('shared map session or registered publisher evidence required')
    # A running registered-cloud publisher can outlive a memory session reset.
    # Preserve legacy replay, explicitly distinguishing its weaker evidence.
    basis = 'recorded_session_match' if 'session' in shared else 'publisher_match_only'
    return basis, {key: first[key] for key in sorted(shared)}


def load_scan(path):
    with np.load(path,allow_pickle=False) as d:
        xyz=d['xyz'][:,:3]; off=d['offsets']; stamp=d['stamp_ns'].astype(np.int64)
        base=d['base_xyz'];quat=d['quat_xyzw']
        provenance=frame_evidence(path,d)
    if (len(stamp)<18 or xyz.ndim!=2 or xyz.shape[1]!=3 or len(off)!=len(stamp)+1 or off[0]!=0 or off[-1]!=len(xyz)
            or (np.diff(off)<0).any() or (np.diff(stamp)<=0).any() or
            base.shape!=(len(stamp),3) or quat.shape!=(len(stamp),4) or
            not np.isfinite(base).all() or not np.isfinite(quat).all()):
        raise ValueError('invalid registered scan series')
    # Recorded extrinsics on G1 15: g1_base_link to livox_frame translation [0,0,.30] m.
    if np.max(abs(np.linalg.norm(quat,axis=1)-1.))>.001:
        raise ValueError('invalid base orientation')
    v=quat[:,:3]; t=2*np.cross(v,[0.,0.,.30])
    origins=base+np.array([0.,0.,.30])+quat[:,3,None]*t+np.cross(v,t)
    return xyz,off,stamp,origins,provenance


def reconstruct(path,sole,origin=None,step=.008):
    xyz,off,stamp,sensors,provenance=load_scan(path)
    if origin is None:
        origin=np.median(sensors,axis=0)
    motion=float(np.max(np.linalg.norm(sensors-origin,axis=1)))
    if motion>.045:
        raise ValueError(f'viewpoint differs by {motion:.4f} m; use a separate keyframe')
    delta=xyz-origin
    r=np.linalg.norm(delta,axis=1)
    good=np.isfinite(r)&(r>.22)&(r<=4.4)
    idx=np.flatnonzero(good);v=delta[good]
    # Evaluate this capture's declared gravity-aligned working volume.
    # The supplied sole is the measured height for the stationary interval.
    good=(np.sum((xyz[idx,:2]-origin[:2])**2,axis=1)<=4.**2)&(xyz[idx,2]>=sole)&(xyz[idx,2]<=sole+1.8)
    idx,v=idx[good],v[good]
    if not len(idx):
        raise ValueError('no finite LiDAR returns in the supported range')
    # Fixed map-frame rays for all cohorts. No range bins: a new near return and
    # an old far return in the same direction must compete.
    az=np.arctan2(v[:,1],v[:,0]);el=np.arctan2(v[:,2],np.hypot(v[:,0],v[:,1]))
    rows=np.ceil(np.pi/step).astype(int)+1
    ray=np.floor((az+np.pi)/step).astype(np.int64)*rows+np.floor((el+np.pi/2)/step).astype(np.int64)
    frames=np.searchsorted(off[1:],idx,side='right')
    gf,chosen,_=ordered_median_indices(ray*len(stamp)+frames,r[idx])
    chosen=idx[chosen];frame=gf%len(stamp);grp=gf//len(stamp)
    cohort=np.minimum(2,3*(stamp[frame]-stamp[0])//(stamp[-1]-stamp[0]+1))
    group=grp*3+cohort
    g,_,counts=ordered_median_indices(group,r[chosen])
    keys=np.unique(g//3)
    ix=np.searchsorted(g,keys[:,None]*3+np.arange(3))
    safe=np.minimum(ix,len(g)-1)
    full=(g[safe]==keys[:,None]*3+np.arange(3)).all(axis=1)
    supported=full&(counts[safe].min(axis=1)>=4)
    # Bound within-cohort spread including range discontinuities and mixed returns.
    order=np.lexsort((r[chosen],grp*3+cohort))
    starts=np.cumsum(counts)-counts
    rr=r[chosen[order]]
    widths=rr[starts+np.ceil(.90*(counts-1)).astype(int)]-rr[starts+np.floor(.10*(counts-1)).astype(int)]
    narrow=supported&(widths[safe].max(axis=1)<=.025)
    # The hit at median range can be on opposite sides of the angular cell
    # in successive scans. Estimate all three coordinates with one vote per
    # source frame, then choose a real return in this cohort closest to that
    # median position. Tangential scatter is important for small objects.
    center=np.column_stack([xyz[chosen[ordered_median_indices(group,xyz[chosen,axis])[1]],axis]
                            for axis in range(3)])
    allgroups=ray*3+np.minimum(2,3*(stamp[frames]-stamp[0])//(stamp[-1]-stamp[0]+1))
    m=np.searchsorted(g,allgroups)
    error=np.linalg.norm(xyz[idx]-center[m],axis=1)
    closest=np.lexsort((error,allgroups))
    _,at=np.unique(allgroups[closest],return_index=True)
    representatives=closest[at]
    indices=idx[representatives[safe]]
    centers=xyz[indices].astype(np.float64)
    # Check full 3D repeatability, including off-axis separation within a ray.
    spans=np.maximum.reduce([np.linalg.norm(centers[:,i]-centers[:,j],axis=1) for i,j in [(0,1),(1,2),(0,2)]])
    witnessed=error[representatives[safe]].max(axis=1)<=.0025
    stable=narrow&witnessed&(spans<=.005)
    # The third chronological cohort is independent of the first two. Output its
    # observed return nearest its coordinate-wise median. Later independent
    # captures test long-term drift.
    out=indices[stable,2]
    summary=dict(source=path.name,origin_map_m=origin.tolist(),max_origin_distance_m=motion,
                 frames=len(stamp),span_s=float(stamp[-1]-stamp[0])*1e-9,
                 sole_z_m=sole,candidate_rays=len(keys),four_distinct_frames_each=int(supported.sum()),
                 within_spread=int(narrow.sum()),locally_repeatable=int(stable.sum()),angular_cell_rad=step)
    return dict(key=keys[stable],xyz=xyz[out],source_index=out,provenance=provenance,
                start_ns=int(stamp[0]), end_ns=int(stamp[-1]),
                frame=np.searchsorted(off[1:],out,side='right'),summary=summary)


def export(path,result):
    n=len(result['xyz'])
    data=np.empty(n,dtype=[('xyz','<f4',3),('source_index','<u4'),('frame','<u4')])
    for k in ('xyz','source_index','frame'):
        data[k]=result[k]
    with path.open('wb') as f:
        f.write((f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z source_index frame\nSIZE 4 4 4 4 4\n'
                 f'TYPE F F F U U\nCOUNT 1 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                 f'POINTS {n}\nDATA binary\n').encode())
        data.tofile(f)


def compare(first,second):
    _,a,b=np.intersect1d(first['key'],second['key'],assume_unique=True,return_indices=True)
    if not len(a):
        return dict(shared_rays=0)
    d=np.linalg.norm(first['xyz'][a].astype(float)-second['xyz'][b],axis=1)*1000
    return dict(shared_rays=len(a),first_only=len(first['key'])-len(a),second_only=len(second['key'])-len(b),
                same_ray_xyz_distance_mm_p50_p90_p95=np.percentile(d,[50,90,95]).tolist(),
                within_5mm=int((d<=5.).sum()))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('capture',type=Path);p.add_argument('prefix',type=Path)
    p.add_argument('--later',type=Path,help='independent later capture in the same localization frame')
    p.add_argument('--sole-z',type=float,required=True,help='measured sole height in the stationary map, in metres')
    opt=p.parse_args()
    result=reconstruct(opt.capture,opt.sole_z)
    report=dict(first=result['summary'],scope='Fixed viewpoint verification; unknown rays omitted. Uncalibrated absolute accuracy. Fixed origin G1-15 mount.')
    if opt.later:
        late=reconstruct(opt.later,opt.sole_z,np.array(result['summary']['origin_map_m']))
        if late['start_ns']<=result['end_ns']:
            raise ValueError('later capture must begin after reference ends')
        basis, evidence = require_common_frame(result['provenance'], late['provenance'])
        report.update(later=late['summary'],independent=compare(result,late),
                      frame_evidence=evidence, comparison_basis=basis)
    opt.prefix.parent.mkdir(parents=True,exist_ok=True)
    export(opt.prefix.with_suffix('.pcd'),result)
    if opt.later:
        # Persist independently repeated and changed XYZ separately; unobserved
        # reference keys are not evidence that a surface disappeared.
        _,i,j=np.intersect1d(result['key'],late['key'],assume_unique=True,return_indices=True)
        agree=np.linalg.norm(result['xyz'][i].astype(float)-late['xyz'][j],axis=1)<=.005
        export(opt.prefix.with_name(opt.prefix.name+'-repeated.pcd'),{k:late[k][j[agree]] for k in ('xyz','source_index','frame')})
    opt.prefix.with_suffix('.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    print(json.dumps(report))
