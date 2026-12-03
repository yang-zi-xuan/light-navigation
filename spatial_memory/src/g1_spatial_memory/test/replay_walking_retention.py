"""Compare C++ Memory against an independent sphere/line-segment interval oracle on real G1 poses.

From the workspace root, compile and run:
  g++ -std=c++17 -O2 -I src/g1_spatial_memory/include src/g1_spatial_memory/src/memory.cpp \
    src/g1_spatial_memory/test/replay_walk.cpp -o /tmp/replay_walk
  python3 src/g1_spatial_memory/test/replay_walking_retention.py PATH/TO/rec1_all /tmp/replay_walk out.json

Only odometry from the archive drives the motion. Inserted anchors are synthetic probes.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import tempfile

import numpy as np

ARCHIVE_SHA = "4cae84484a8a66f4e65a6e0d6a7563727dd78bfec862bd14205a1c05369948a1"
RADIUS = 6.0
GAP_NS = 350000000
OUTSIDE_NS = 10000000000


def load(folder):
    digest=hashlib.sha256()
    rows=[]
    files=sorted(folder.glob("chunk_*.npz"))
    for path in files:
        digest.update(path.name.encode())
        digest.update(hashlib.sha256(path.read_bytes()).digest())
        with np.load(path,allow_pickle=False) as chunk:
            if chunk["odom"].size:
                rows.append(chunk["odom"][:,:4])
    if digest.hexdigest()!=ARCHIVE_SHA:
        raise ValueError("expected archive rec1_all from 2026-11-09")
    poses=np.vstack(rows)
    if not np.isfinite(poses).all() or np.any(np.diff(poses[:,0])<=0):
        raise ValueError("invalid odometry")
    # Float64 seconds are the stored source precision. Preserve intervals and translate the
    # origin before conversion so no new absolute ROS timing precision is implied.
    times=np.rint((poses[:,0]-poses[0,0])*1e9).astype(np.int64)+1000000000
    return times,poses[:,1:],len(files)


def make_anchors(t,xyz):
    gaps=np.flatnonzero(np.diff(t)>GAP_NS)
    births=set(np.searchsorted(t,np.arange(t[0],t[-1],12e9,dtype=np.int64)).tolist())
    # Include points born shortly before real recording gaps, while there is time to leave range.
    births.update(np.searchsorted(t,np.maximum(t[0],t[gaps]-4000000000)).tolist())
    births.add(len(t)-1)
    anchors=[]
    for birth in sorted(births):
        offsets=[(0.,0.,0.)]
        for d in (1.,-1.):
            for axis in (0,1):
                off=[0.,0.,0.]
                off[axis]=d*5.95
                offsets.append(off)
        for off in offsets:
            point=xyz[birth]+np.array(off)
            point[2]+=0.0001*len(anchors)
            # The core returns actual float32 measurements; use the same exact input on both sides.
            anchors.append((birth,point.astype(np.float32).astype(float)))
    return anchors


def reference(t,xyz,birth,point):
    # Solve |a + u*d - p|^2 = R^2 directly as a quadratic. On each resulting open
    # interval the midpoint determines membership. Boundary contact resets the timer.
    outside=None
    reentries,gap_breaks=0,0
    first_reentry,first_gap=None,None
    for i in range(birth+1,len(t)):
        start,end=int(t[i-1]),int(t[i])
        a=xyz[i-1]-point
        step=xyz[i]-xyz[i-1]
        dt=end-start
        if dt>GAP_NS:
            if outside is not None:
                gap_breaks+=1
                if first_gap is None:
                    first_gap=i
            outside=float(end) if np.linalg.norm(xyz[i]-point)>RADIUS else None
            continue
        qa=float(step@step)
        qb=2*float(a@step)
        qc=float(a@a)-RADIUS**2
        cuts=[0.,1.]
        discriminant=qb*qb-4*qa*qc
        if qa>0 and discriminant>=0:
            root=math.sqrt(discriminant)
            cuts.extend(u for u in ((-qb-root)/(2*qa),(-qb+root)/(2*qa)) if 0.<u<1.)
        cuts=sorted(set(cuts))
        for j,(lo,hi) in enumerate(zip(cuts,cuts[1:])):
            if j and outside is not None:
                reentries+=1
                if first_reentry is None:
                    first_reentry=i
                outside=None
            mid=(lo+hi)*.5
            if (qa*mid+qb)*mid+qc <= 0:
                if outside is not None:
                    reentries+=1
                    if first_reentry is None:
                        first_reentry=i
                outside=None
                continue
            if outside is None:
                outside=start+lo*dt
            hi_at=start+hi*dt
            # At a root, equality belongs to the closed in-range sphere.
            end_is_root=hi<1 or (hi==1 and abs((qa+qb)+qc)<1e-12)
            if hi_at-outside>OUTSIDE_NS or (hi_at-outside>=OUTSIDE_NS and not end_is_root):
                return i,reentries,gap_breaks,first_reentry,first_gap
        if np.linalg.norm(xyz[i]-point)<=RADIUS:
            outside=None
    return -1,reentries,gap_breaks,first_reentry,first_gap


def run_core(exe,t,xyz,anchors):
    seeded={}
    for birth,p in anchors:
        seeded.setdefault(birth,[]).append(p)
    with tempfile.TemporaryDirectory() as tmp:
        file=Path(tmp)/"walking.fixture"
        with file.open("w",encoding="ascii") as out:
            print(len(t),len(anchors),file=out)
            for i,(stamp,base) in enumerate(zip(t,xyz)):
                batch=seeded.get(i,[])
                print(int(stamp),*(repr(float(v)) for v in base),len(batch),file=out)
                for point in batch:
                    print(*(repr(float(v)) for v in point),file=out)
        proc=subprocess.run([str(exe.resolve()),str(file)],capture_output=True,text=True,check=True)
    lines=proc.stdout.splitlines()
    gaps,alive,forgotten=map(int,lines[0].split())
    return [int(s) for s in lines[1:]],gaps,alive,forgotten


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("archive","fixture_exe","output"):
        p.add_argument(name,type=Path)
    args=p.parse_args()
    t,xyz,chunks=load(args.archive)
    anchors=make_anchors(t,xyz)
    actual,gaps,alive,forgotten=run_core(args.fixture_exe,t,xyz,anchors)
    oracle=[reference(t,xyz,b,pt) for b,pt in anchors]
    if len(oracle)!=len(actual):
        raise ValueError("output count mismatch")
    mismatches=[i for i,row in enumerate(oracle) if row[0]!=actual[i]]
    gap_poses=np.flatnonzero(np.diff(t)>GAP_NS)+1
    if gaps!=len(gap_poses):
        raise ValueError("miscounted trajectory gaps")
    def seconds(index):
        return None if index is None or index<0 else round(float(t[index]-t[0])*1e-9,9)
    def details(i):
        b,pt=anchors[i]
        row=oracle[i]
        return dict(anchor_index=i,map_xyz_m=pt.tolist(),birth_offset_s=seconds(b),
                    core_expiry_offset_s=seconds(actual[i]),reference_expiry_offset_s=seconds(row[0]),
                    first_reentry_offset_s=seconds(row[3]),first_gap_interrupting_outside_offset_s=seconds(row[4]))
    categories={
        "reentered_then_expired":lambda r:r[1] and r[0]>=0,
        "interrupted_by_recording_gap":lambda r:r[2]>0,
        "retained_at_end":lambda r:r[0]<0,
    }
    examples={}
    for name,select in categories.items():
        i=next((i for i,row in enumerate(oracle) if select(row)),None)
        if i is None:
            raise ValueError("missing trajectory case: "+name)
        examples[name]=details(i)
    result={
        "archive":"2026-11-09 G1-15 rec1_all, odom columns source seconds and XYZ",
        "archive_aggregate_sha256":ARCHIVE_SHA,"chunks":chunks,"pose_count":len(t),
        "duration_s":seconds(len(t)-1),"path_length_xyz_m":float(np.linalg.norm(np.diff(xyz,axis=0),axis=1).sum()),
        "source":"Recorded LIO trajectory. Fixed synthetic anchors are never refreshed; no scene or contact ground truth.",
        "anchor_generation":"Projected map-axis offsets 0 and +/-5.95 m in X/Y from selected recorded poses; tiny deterministic Z separation. Single admission per anchor.",
        "oracle":"Independent quadratic roots and midpoint classification on each valid straight segment; first sampled removal time compared by exact trajectory index. Radius contact interrupts outside time; gaps restart at their ending sample.",
        "radius_m":RADIUS,"outside_timeout_s":10.0,"max_pose_gap_s":0.35,
        "gap_end_offsets_s":[seconds(int(i)) for i in gap_poses],
        "anchor_count":len(anchors),"birth_frames":len(set(i for i,_ in anchors)),
        "core_forgotten":forgotten,"core_retained_at_end":alive,"core_gap_count":gaps,
        "reference_forgotten":sum(row[0]>=0 for row in oracle),
        "anchors_with_preexpiry_reentry":sum(row[1]>0 for row in oracle),
        "anchors_with_interrupted_outside_timer":sum(row[2]>0 for row in oracle),
        "mismatch_count":len(mismatches),"mismatches":[details(i) for i in mismatches],"examples":examples,
        "passed":not mismatches}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    if mismatches:
        raise AssertionError("C++ versus reference expiry mismatch; see output")
    print(f"{len(anchors)} anchors, {forgotten} expired, {alive} retained, {gaps} gaps, all matched")


if __name__=="__main__":
    main()
