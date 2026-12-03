#!/usr/bin/env python3
"""Extract physically observed representatives of locally repeatable surfaces.

The first two chronological cohorts estimate and cross-check local tangent planes.
The frozen model selects points only in the third cohort. Unsupported geometry
and every rejected measurement retain their own raw coordinates and provenance.
"""
import argparse
import itertools
import json
from pathlib import Path
import numpy as np


UNKNOWN, STABLE, OFF_BAND, TRAINING = range(4)
BAND_M = .0015
# Use overlap on all axes so a plane straddling a 3-D bin boundary has support
# from both sides of its measured thickness.
SCALES_M = ((.10,.035,12),(.065,.025,8))



def local_plane(points, times):
    """Plane fit, with temporal and tangential support for both dimensions."""
    if len(points) < 30 or len(np.unique(times)) < 3:
        return None
    center = np.mean(points, axis=0)
    local = points - center
    vals, vecs = np.linalg.eigh(local.T @ local / len(local))
    if vals[1] < .014**2 or vals[0] > .30*vals[1]:
        return None
    normal = vecs[:,0]
    height = local @ normal
    # Trim isolated large returns when fitting the normal. All points remain
    # involved in compatibility checks below.
    low, high = np.percentile(height, [5,95])
    trimmed = points[(height >= low) & (height <= high)]
    local = trimmed - trimmed.mean(axis=0)
    _, vecs = np.linalg.eigh(local.T @ local)
    normal = vecs[:,0]
    center += np.median((points-center) @ normal)*normal
    return center, normal, vecs[:,1:]


def compatible(points, times, plane, min_per_cell):
    """Veto temporal shifts, patches with steps, and parallel separated modes."""
    if len(points) < 24 or len(np.unique(times)) < 3:
        return False
    center, normal, tangents = plane
    delta = points-center
    height = delta @ normal
    if abs(np.median(height)) > .002 or np.percentile(abs(height),90) > .020:
        return False
    distance = delta @ tangents
    # A minority spatially coherent step should not be assigned to the wall.
    # Require individually consistent median heights over populated subregions.
    cell = np.floor(distance/.035).astype(np.int32)
    _, labels, counts = np.unique(cell,axis=0,return_inverse=True,return_counts=True)
    labels = labels.reshape(-1)
    valid = np.flatnonzero(counts >= min_per_cell)
    if len(valid) < 3:
        return False
    for i in valid:
        h = height[labels==i]
        median = np.median(h)
        # A coherent step must exceed the sampling uncertainty of its median.
        error = 1.86*np.median(abs(h-median))/np.sqrt(len(h))
        if abs(median) > .0035 + 2*error:
            return False
    # Two overlapping parallel layers can have a midpoint with no physical
    # samples. Reject a persistent valley (4 mm bins) between populated peaks.
    hist, _ = np.histogram(height, bins=np.arange(-.026,.0261,.004))
    for i in range(1,len(hist)-1):
        smaller = min(hist[:i].max(),hist[i+1:].max())
        if smaller >= max(6,len(points)*.09) and hist[i] < .38*smaller:
            return False
    return True


class Grid:
    def __init__(self, xyz, patch_m):
        # int64 packed coordinates avoid millions of Python tuple keys.
        cells = np.floor(xyz/patch_m).astype(np.int64)
        if (abs(cells) >= 2**19).any():
            raise ValueError('coordinates exceed the supported local-map range')
        keys = self.pack(cells)
        self.order = np.argsort(keys,kind='stable')
        unique, start, count = np.unique(keys[self.order],return_index=True,return_counts=True)
        self.groups = {int(k):(int(s),int(s+n)) for k,s,n in zip(unique,start,count)}
        self.cells = cells[self.order[start]]

    @staticmethod
    def pack(cells):
        return ((cells[...,0]+2**19)<<40) | ((cells[...,1]+2**19)<<20) | (cells[...,2]+2**19)

    def indices(self, key):
        lo, hi = self.groups.get(int(key),(0,0))
        return self.order[lo:hi]


def build_surface_layers(xyz, frame_ids, cohorts=None):
    """Return class per source row; the raw pool and true XYZ remain intact."""
    xyz = np.asarray(xyz)
    ids = np.asarray(frame_ids)
    if xyz.ndim != 2 or xyz.shape[1]!=3 or ids.shape != (len(xyz),):
        raise ValueError('expected N finite XYZ rows and N integral acquisition stamps')
    if ids.dtype.kind not in 'iu' or not np.isfinite(xyz).all():
        raise ValueError('invalid point or frame identifier')
    classes = np.zeros(len(xyz),dtype='u1')
    unique, inverse = np.unique(ids,return_inverse=True)
    report = dict(frames=len(unique), band_half_width_m=BAND_M, scales_m=[s[0] for s in SCALES_M],
                  eligible_patches=0, tested_patches=0, unsupported_reason=None)
    if len(unique)<9:
        report['unsupported_reason']='insufficient_independent_frames'
        return classes,report
    if cohorts is None:
        epoch = np.minimum(2,3*inverse.reshape(-1)//len(unique)).astype('u1')
    else:
        epoch=np.asarray(cohorts)
        if epoch.shape!=ids.shape or not np.isin(epoch,[0,1,2]).all():
            raise ValueError('invalid acquisition cohorts')
        times=[ids[epoch==i] for i in range(3)]
        if any(len(np.unique(t))<3 for t in times):
            report['unsupported_reason']='insufficient_independent_frames'
            return classes,report
        if not (times[0].max()<times[1].min() and times[1].max()<times[2].min()):
            raise ValueError('overlapping measurement cohorts')
    classes[epoch<2] = TRAINING
    report['first_evaluation_frame']=int(np.min(ids[epoch==2]))
    for patch_m,halo_m,min_per_cell in SCALES_M:
        # Ambiguous large patches can contain a smaller, well-supported face.
        # Only unresolved rows are reconsidered, using all surrounding raw data.
        _classify_scale(xyz,ids,epoch,classes,report,patch_m,halo_m,min_per_cell)
    return classes,report


def _classify_scale(xyz,ids,epoch,classes,report,patch_m,halo_m,min_per_cell):
    grid = Grid(xyz,patch_m)
    neighbours = np.array(list(itertools.product((-1,0,1),repeat=3)))
    for cell in grid.cells:
        target = grid.indices(grid.pack(cell))
        target = target[(epoch[target]==2) & (classes[target]==UNKNOWN)]
        if not len(target):
            continue
        report['tested_patches']+=1
        center = (cell+.5)*patch_m
        # Per-neighbour support subsampling bounds fit cost. The final band is
        # applied to every original target point, with no resampling of output.
        member = []
        for key in grid.pack(cell+neighbours):
            rows = grid.indices(key)
            if len(rows):
                member.append(rows[::max(1,(len(rows)+2399)//2400)])
        support = np.concatenate(member)
        support = support[(abs(xyz[support]-center)<=patch_m/2+halo_m).all(axis=1)]
        cohorts = [support[epoch[support]==k] for k in range(3)]
        fits = [local_plane(xyz[ix].astype(float), ids[ix]) for ix in cohorts[:2]]
        if any(f is None for f in fits):
            continue
        # Fail closed when independent normals disagree across the cell footprint.
        p,n,_ = fits[0]
        q,m,_ = fits[1]
        if n @ m < 0:
            m=-m
        if np.linalg.norm(n-m)>.045 or abs((center-p)@n-(center-q)@m)>.002:
            continue
        # Freeze the first model. The final cohort can veto a patch on genuine
        # change; its returns never determine the plane or move measured XYZ.
        if not all(compatible(xyz[ix],ids[ix],fits[0],min_per_cell) for ix in cohorts):
            continue
        err = (xyz[target]-p) @ n
        classes[target] = np.where(abs(err)<=BAND_M,STABLE,OFF_BAND)
        report['eligible_patches']+=1



def region_layers(region, limit):
    points = [p for p in region.get('points',[]) if p['last_evidence']!='passes'
              and p['visibility']!='contradicted']
    if region.get('status')!='ok' or not points:
        return dict(status='undetermined', scope='returned_samples_only', reason='no_eligible_geometry')
    xyz = np.array([[p['position'][a] for a in 'xyz'] for p in points])
    ids = np.array([int(p['last_direct_ns']) for p in points],dtype=np.int64)
    classes, report = build_surface_layers(xyz,ids)
    selected = np.flatnonzero(classes==STABLE)
    shown = selected[np.linspace(0,len(selected)-1,min(limit,len(selected)),dtype=int)]
    return dict(status='ok' if len(selected) else 'undetermined',scope='returned_samples_only',
                query_truncated=bool(region.get('truncated')),sample_count=len(points),model=report,
                class_counts=counts(classes),representatives=[points[i] for i in shown],
                basis='original_registered_xyz_selected_by_temporal_agreement',
                uncertainty='band width describes representation only; absolute accuracy is uncalibrated')


def counts(classes):
    return {label:int(np.count_nonzero(classes==i)) for i,label in
            enumerate(('unresolved','stable','outside_band','training'))}


def write_pcd(path, xyz, source, frames, classes):
    dtype=np.dtype([('xyz','<f4',(3,)),('source_index','<u4'),('frame','<u4'),('role','u1')])
    with path.open('wb') as f:
        f.write((f'# .PCD v0.7\nVERSION .7\nFIELDS x y z source_index frame role\nSIZE 4 4 4 4 4 1\n'
                 f'TYPE F F F U U U\nCOUNT 1 1 1 1 1 1\nWIDTH {len(xyz)}\nHEIGHT 1\n'
                 f'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\nDATA binary\n').encode())
        for start in range(0,len(xyz),65536):
            sl=slice(start,start+65536)
            rows=np.empty(len(xyz[sl]),dtype=dtype)
            rows['xyz'],rows['source_index'],rows['frame'],rows['role']=xyz[sl],source[sl],frames[sl],classes[sl]
            f.write(rows.tobytes())


def main():
    import hashlib
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('recording',type=Path)
    ap.add_argument('prefix',type=Path)
    ap.add_argument('--box',type=float,nargs=6,metavar=('xmin','ymin','zmin','xmax','ymax','zmax'))
    args=ap.parse_args()
    with np.load(args.recording,allow_pickle=False) as data:
        xyz=data['xyz']
        stamp=data['stamp_ns']
        offsets=data['offsets']
    if (xyz.ndim!=2 or xyz.shape[1]!=3 or stamp.ndim!=1 or stamp.dtype.kind not in 'iu' or
            offsets.dtype.kind not in 'iu' or offsets.shape!=(len(stamp)+1,) or offsets[0]!=0 or
            offsets[-1]!=len(xyz) or np.any(offsets[1:]<offsets[:-1]) or np.any(stamp[1:]<=stamp[:-1]) or
            len(xyz)>=2**32 or not np.isfinite(xyz).all()):
        raise ValueError('invalid single-session registered recording')
    keep=np.ones(len(xyz),dtype=bool)
    if args.box:
        box=np.asarray(args.box)
        if not np.isfinite(box).all() or (box[:3]>=box[3:]).any():
            raise ValueError('invalid map frame box')
        keep=((xyz>=box[:3]) & (xyz<=box[3:])).all(axis=1)
    source=np.flatnonzero(keep).astype('<u4')
    frames=np.searchsorted(offsets[1:],source,side='right').astype('<u4')
    xyz=xyz[keep]
    classes,report=build_surface_layers(xyz,stamp[frames])
    report.update(source=str(args.recording.resolve()),source_sha256=hashlib.sha256(args.recording.read_bytes()).hexdigest(),
                  source_stamps_ns=stamp.astype(str).tolist(),box=args.box,class_counts=counts(classes),
                  source_index='zero-based row of input xyz',role_codes=dict(unresolved=0,stable=1,outside_band=2,training=3),
                  scope='single-session recording; training and rejected returns available in classified file')
    args.prefix.parent.mkdir(parents=True,exist_ok=True)
    stem=str(args.prefix)
    write_pcd(Path(stem+'-classified.pcd'),xyz,source,frames,classes)
    chosen=classes==STABLE
    write_pcd(Path(stem+'-stable.pcd'),xyz[chosen],source[chosen],frames[chosen],classes[chosen])
    Path(stem+'-report.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    print(json.dumps(report['class_counts']))


if __name__=='__main__':
    main()
