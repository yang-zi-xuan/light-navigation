"""Compare two timestamped, registered observations in their common map, without re-aligning."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from repeat_view import archive_digest, frame_evidence, require_common_frame


def read_window(path):
    sha256 = archive_digest(path)
    with np.load(path,allow_pickle=False) as d:
        provenance = frame_evidence(path, d, archive_sha256=sha256)
        stamps=d['stamp_ns']
        bounds=d['offsets']
        xyz=d['xyz']
        if (len(stamps)<12 or len(bounds)!=len(stamps)+1 or not np.all(np.diff(stamps)>0)
                or bounds[0]!=0 or bounds[-1]!=len(xyz) or (np.diff(bounds)<0).any()):
            raise ValueError('invalid or insufficient timestamped input')
        # Disjoint windows let three estimates disagree under motion or missing observations.
        windows=[]
        for frames in np.array_split(np.arange(len(stamps)),3):
            points=xyz[bounds[frames[0]]:bounds[frames[-1]+1],:3]
            points=points[np.isfinite(points).all(axis=1)]
            windows.append(cKDTree(points))
        return stamps,windows,provenance,sha256


def profile(tree,center,n):
    # More than 60 mm of change or a newly empty region can remove all support.
    # Treat missing coverage as unresolved instead of returning a zero displacement.
    ids=tree.query_ball_point(center,.064)
    if len(ids)<12:
        return None
    offsets=tree.data[ids]-center
    signed=offsets@n
    perp=offsets-np.outer(signed,n)
    valid=(np.abs(signed)<=.060)&((perp*perp).sum(axis=1)<=.018**2)
    if valid.sum()<12:
        return None
    x=signed[valid]
    return np.array([np.median(x),np.quantile(x,.95)-np.quantile(x,.05)])


def quant(x):
    return np.round(np.percentile(x,[10,50,90,95]),3).tolist() if len(x) else []


def transform_check(rows):
    # Fit a small rigid displacement on spatially disjoint cells, then check
    # its predicted normal offsets on other cells in the untouched map frame.
    if len(rows)<40:
        return dict(status='insufficient_overlap')
    pos=np.array([r[0] for r in rows])
    normal=np.array([r[1] for r in rows])
    y=np.array([r[2] for r in rows])
    keys=np.floor(pos/.45).astype('int64')
    held=(keys@np.array([73,131,193])%5)<2
    train=~held
    if min(held.sum(),train.sum())<18:
        return dict(status='insufficient_spatial_split')
    pivot=pos[train].mean(axis=0)
    design=np.column_stack([normal,np.cross(pos-pivot,normal)])
    a=design[train];z=y[train]
    w=np.ones(len(z))
    for _ in range(8):
        weighted=a*np.sqrt(w[:,None])
        coeff,_,rank,s=np.linalg.lstsq(weighted,z*np.sqrt(w),rcond=None)
        if rank<6 or s[-1]<.04*s[0]:
            return dict(status='underconstrained',singular_values=s.tolist())
        w=np.minimum(1.,3./np.maximum(abs(z-a@coeff),1e-8))
    raw=abs(y[held]);fixed=abs(y[held]-design[held]@coeff)
    # A low fitting residual cannot authorize a retroactive change of live
    # geometry, sensor poses or robot TF. This is a held-out diagnosis only.
    return dict(status='diagnostic_only',train=int(train.sum()),held=int(held.sum()),
                reference_center_m=pivot.tolist(),apparent_translation_mm=coeff[:3].tolist(),
                apparent_rotation_deg=np.degrees(coeff[3:]*.001).tolist(),
                held_raw_mm=quant(raw),held_after_linear_compensation_mm=quant(fixed),
                held_within_5mm=[int((raw<=5).sum()),int((fixed<=5).sum())])


def audit(a,b,base,sole):
    a_stamps,early,first_frame,ha=read_window(a)
    b_stamps,late,second_frame,hb=read_window(b)
    basis, evidence = require_common_frame(first_frame, second_frame)
    if a_stamps[-1]>=b_stamps[0]:
        raise ValueError('recordings must be sequential non-overlapping intervals')
    geom=early[0]
    sampled=geom.data[::7]
    if base is not None:
        sampled=sampled[np.sum((sampled[:,:2]-base)**2,axis=1)<=4.**2]
    if sole is not None:
        sampled=sampled[(sampled[:,2]>=sole)&(sampled[:,2]<=sole+1.8)]
    # One anchor per occupied 6 cm cell. Limit work using a deterministic permutation.
    _,idx=np.unique(np.floor(sampled/.06).astype(np.int32),axis=0,return_index=True)
    rng=np.random.default_rng(827);rng.shuffle(idx)
    rows=[];counts=dict(tested=0,insufficient_orientation=0,non_unique_normal=0,missing_support=0,measured=0)
    for p in sampled[idx[:6000]]:
        counts['tested']+=1
        ids=geom.query_ball_point(p,.06)
        if len(ids)<24:
            counts['insufficient_orientation']+=1
            continue
        xyz=geom.data[ids];center=xyz.mean(axis=0)
        val,v=np.linalg.eigh(np.cov(xyz.T))
        if val[1]<.011**2 or val[0]>.22*val[1]:
            counts['non_unique_normal']+=1
            continue
        n=v[:,0];n*=1 if n[np.argmax(abs(n))]>=0 else -1
        # Orient the sampling cylinder once. All evaluation uses other windows.
        center=p-n*((p-center)@n)
        patches=[profile(t,center,n) for t in early[1:]+late]
        if any(r is None for r in patches):
            counts['missing_support']+=1
            continue
        vals=np.array(patches)*1000
        offset=np.median(vals[2:,0])-np.median(vals[:2,0])
        wobble=np.ptp(vals[:2,0])+np.ptp(vals[2:,0])
        rows.append((center,n,offset,wobble,np.median(vals[:,1])))
        counts['measured']+=1
    # Several independent surface normals can constrain a local 3-D shift.
    # Retain conditioning and within-window disagreement; a smooth wall only
    # gives a normal component and cannot certify lateral accuracy.
    groups={}
    for row in rows:
        groups.setdefault(tuple(np.floor(row[0]/.45).astype(int)),[]).append(row)
    models=[]
    for key,group in groups.items():
        if len(group)<9:
            continue
        ns=np.array([r[1] for r in group]); shifts=np.array([r[2] for r in group])
        relative,_,rank,sv=np.linalg.lstsq(ns,shifts,rcond=None)
        if rank<3 or sv[-1]<.2*sv[0]:
            continue
        models.append(dict(cell=[int(k) for k in key], count=len(group),
                           translation_mm=np.round(relative,3).tolist(),
                           magnitude_mm=round(float(np.linalg.norm(relative)),3),
                           residual_p90_mm=round(float(np.percentile(abs(ns@relative-shifts),90)),3)))
    offsets=np.abs([r[2] for r in rows]); widths=[r[4] for r in rows]
    return dict(files=[a.name,b.name],sha256=[ha,hb],gap_between_starts_s=(int(b_stamps[0])-int(a_stamps[0]))*1e-9,
                frame_evidence=evidence,comparison_basis=basis,
                counts=counts,local_base_xy_m=base,sole_z_m=sole,
                held_out_rigid_check=transform_check(rows),
                quantile_order=[10,50,90,95],abs_normal_offset_mm=quant(offsets),
                within_window_center_range_sum_mm=quant([r[3] for r in rows]),profile_width90_mm=quant(widths),
                supported_within_5mm=int((offsets<=5).sum()),multinormal_cells=len(models),
                apparent_3d_shift_mm=quant([r['magnitude_mm'] for r in models]),cells=models,
                scope='In existing map coordinates; no relative registration applied. Overlapping observed geometry only. Each projection measures a local median shift. Neighbouring independent normals constrain an apparent translation; curvature, association and scene change can also affect it. No fiducial truth or static labels.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('first',type=Path);parser.add_argument('second',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--base-xy',nargs=2,type=float,help='restrict anchor selection to the 4 m local horizontal radius')
    parser.add_argument('--sole-z',type=float,help='restrict anchors to the 1.8 m measured vertical band')
    args=parser.parse_args();r=audit(args.first,args.second,args.base_xy,args.sole_z)
    args.output.write_text(json.dumps(r,indent=2),encoding='utf8')
    print({k:v for k,v in r.items() if k not in ('cells','scope','sha256')})
