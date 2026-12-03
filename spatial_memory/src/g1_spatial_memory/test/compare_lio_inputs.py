"""Compare the paired native LIO streams on the same held-out wall patches and stamps."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from analyze_lio_walls import summarize, wall_patches


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    data=np.load(args.archive,allow_pickle=False)
    ts=data['stamp_ns']
    ats=data['accum_stamp_ns']
    ix=np.searchsorted(ts,ats)
    if not np.array_equal(ts[ix],ats):raise ValueError('native batch needs a matching registered end stamp')
    registered,offsets=data['xyz'],data['offsets']
    raw_parts=[registered[lo:hi] for lo,hi in zip(offsets[ix],offsets[ix+1])]
    # Compare only the overlapping end stamps; a native batch can include earlier scans.
    off=np.r_[0,np.cumsum([len(v) for v in raw_parts])]
    raw=np.concatenate(raw_parts)
    initial=15
    patches=wall_patches(raw[:off[initial]])
    streams={}
    for label,points,offsets in [('registered',raw,off),('native',data['accum_xyz'],data['accum_offsets'])]:
        rows=summarize(points,offsets,patches,initial)
        streams[label]={'count':len(points),'rows':rows}
    signatures=lambda rows:{tuple(r['center']):r for r in rows}
    r=signatures(streams['registered']['rows']);a=signatures(streams['native']['rows']);common=sorted(r.keys()&a.keys())
    metrics=['width90_mm','single_frame_width90_median_mm','frame_median_span90_mm','median_residual_mm']
    for source,table in [('registered',r),('native',a)]:
        streams[source]['matched_patch_medians']={m:round(float(np.median([table[k][m] for k in common])),3) for m in metrics}
    poses=data['base_xyz']; qs=data['quat_xyzw'];q=qs/np.linalg.norm(qs,axis=1)[:,None]
    result=dict(protocol='same end stamps and same frozen reference patches. Training on first 15 paired registered scans only. Width is P95-P05 along local plane normal; no external truth.',sha256=hashlib.sha256(args.archive.read_bytes()).hexdigest(),pose_translation_excursion_m=float(np.linalg.norm(poses-poses[0],axis=1).max()),pose_angle_excursion_deg=float(np.rad2deg(2*np.arccos(np.clip(abs(q@q[0]),0,1))).max()),raw_frames=len(ts),native_frames=len(ats),training_frames=initial,source_span_s=(int(ts[-1])-int(ts[0]))/1e9,common_patches=len(common),registered=streams['registered'],native=streams['native'],improved_width_patches=sum(a[k]['width90_mm']<r[k]['width90_mm'] for k in common))
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print(result['common_patches'],result['improved_width_patches'],[(k,streams[k]['matched_patch_medians']) for k in streams])


if __name__=='__main__':
    main()
