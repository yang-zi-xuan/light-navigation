"""Measure normal scatter of vertical planar patches in an exact-stamp LIO recording."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def wall_patches(xyz):
    # Select using initial scans only. All later scans evaluate the same frozen patches.
    stride=.45
    cells=np.floor(xyz/stride).astype(np.int32)
    keys,labels,counts=np.unique(cells,axis=0,return_inverse=True,return_counts=True)
    selected=[]
    for k in np.argsort(-counts):
        if counts[k]<75:
            break
        pts=xyz[labels==k].astype(float)
        center=np.median(pts,axis=0)
        if not .7<np.linalg.norm(center)<5.5:
            continue
        _,singular,v=np.linalg.svd(pts-center,full_matrices=False)
        if abs(v[-1,2])>.35 or singular[1]/len(pts)**.5<.059:
            continue
        residual=(pts-center)@v[-1]
        q=np.percentile(residual,[5,95])
        if q[1]-q[0]>.038 or np.percentile(abs(residual),98)>.033:
            continue
        if any(np.linalg.norm(center-c)<.67 for c,n in selected):
            continue
        selected.append((center,v[-1]))
        if len(selected)>=12:
            break
    return selected


def spread(values):
    q=np.percentile(values,[5,95])
    return float((q[1]-q[0])*1000)


def summarize(xyz,offsets,patches,start):
    tree=cKDTree(xyz)
    rows=[]
    for center,normal in patches:
        ids=np.asarray(tree.query_ball_point(center,.18),dtype=int)
        ids=ids[ids>=offsets[start]]
        if not len(ids):continue
        pts=xyz[ids]
        residual=(pts-center)@normal
        frames=np.searchsorted(offsets[1:],ids,side='right')
        stats=[]
        for frame in np.unique(frames):
            h=residual[frames==frame]
            if len(h)>=6:
                stats.append((np.median(h), spread(h)))
        if len(stats)<8:continue
        stats=np.array(stats)
        rows.append(dict(center=center.round(4).tolist(),normal=normal.round(5).tolist(),
                         samples=len(ids),frames=len(stats),width90_mm=round(spread(residual),3),
                         single_frame_width90_median_mm=round(float(np.median(stats[:,1])),3),
                         frame_median_span90_mm=round(spread(stats[:,0]),3),
                         median_residual_mm=round(float(np.median(residual))*1000,3)))
    return rows


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('archive',type=Path)
    a.add_argument('output',type=Path)
    a.add_argument('--candidate',type=Path,help='same-order admitted XYZ and offsets, one row per source frame')
    args=a.parse_args()
    d=np.load(args.archive,allow_pickle=False)
    xyz,offsets=d['xyz'],d['offsets']
    start=min(15,len(offsets)//5)
    patches=wall_patches(xyz[:offsets[start]])
    result=dict(archive_sha256=hashlib.sha256(args.archive.read_bytes()).hexdigest(),frames=len(offsets)-1,
                training_frames=start,source_count=len(xyz),reference_scope='initial scans, 0.45 m cells; validation uses 0.18 m spheres',
                raw=summarize(xyz,offsets,patches,start))
    if args.candidate:
        f=np.load(args.candidate,allow_pickle=False)
        result['candidate']=summarize(f['xyz'],f['offsets'],patches,start)
        result['candidate_count']=len(f['xyz'])
    for name in ('raw','candidate'):
        if name not in result:continue
        result[name+'_patch_medians']={k:round(float(np.median([r[k] for r in result[name]])),3)
            for k in ('width90_mm','single_frame_width90_median_mm','frame_median_span90_mm')} if result[name] else {}
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print({k:v for k,v in result.items() if k not in ('raw','candidate')},len(result['raw']))


if __name__=='__main__':
    main()
