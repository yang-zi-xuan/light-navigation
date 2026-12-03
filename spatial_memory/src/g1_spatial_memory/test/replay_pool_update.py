"""Compare the old 50/25 and current 25 policies on the archived 149 measured scans.

Each --*-package directory must contain src/memory.cpp and include/g1_spatial_memory/memory.hpp.
Use the previous on-board release's src/g1_spatial_memory for --baseline-package.
Stats and positions come from the C++ implementations. Holdout XYZ never enter the training map.
"""
import argparse
import hashlib
import json
import platform
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from scipy.spatial import cKDTree
from replay_reserve import convert, EXPECTED_SHA256


def source_hashes(pkg):
    return {name:hashlib.sha256((pkg/name).read_bytes()).hexdigest() for name in (
        'src/memory.cpp','include/g1_spatial_memory/memory.hpp')}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline-package',required=True,type=Path)
    parser.add_argument('--current-package',type=Path,default=Path(__file__).resolve().parents[1])
    parser.add_argument('--input',required=True,type=Path)
    parser.add_argument('--out',required=True,type=Path)
    parser.add_argument('--compiler',default='g++')
    args=parser.parse_args()
    runs=[]
    with tempfile.TemporaryDirectory() as temp:
        tmp=Path(temp)
        stream=tmp/'archive.bin'
        convert(args.input,stream)
        with np.load(args.input,allow_pickle=False) as archive:
            xyz,offsets,bases=(archive[k] for k in ('xyz','offsets','base_xyz'))
            holdout=[]
            for i in range(119,149):
                points=xyz[offsets[i]:offsets[i+1]]
                holdout.append(points[np.sum((points-bases[i])**2,axis=1)<=36.])
            holdout=np.concatenate(holdout)
        for name,pkg,limits in [('previous',args.baseline_package,(50,25)),
                                ('adaptive',args.current_package,(25,))]:
            exe=tmp/(name+'.exe')
            subprocess.run([args.compiler,'-std=c++17','-O2','-I',str(pkg/'include'),
                            str(Path(__file__).with_name('replay_admission.cpp')),
                            str(pkg/'src/memory.cpp'),'-o',str(exe)],check=True)
            for limit in limits:
                for capacity in (524288,4194304):
                    dump=tmp/'train.f32'
                    output=subprocess.check_output([str(exe),str(stream),str(capacity),str(limit),str(dump)])
                    result=json.loads(output)
                    train=np.fromfile(dump,dtype=np.float32).reshape(-1,3)
                    d=cKDTree(train).query(holdout)[0]
                    result.update(policy=name,bucket_limit=limit,capacity=capacity,
                                  train_points=len(train),holdout_samples=len(d),
                                  holdout_nearest_mm_p95=float(np.percentile(d,95)*1000),
                                  holdout_fraction_within_cm=float(np.mean(d<=.01)))
                    runs.append(result)
    out=dict(platform=platform.platform(),compiler=subprocess.check_output(
             [args.compiler,'--version'],text=True).splitlines()[0],archive_sha256=EXPECTED_SHA256,
             previous_sha256=source_hashes(args.baseline_package),current_sha256=source_hashes(args.current_package),
             method='First 119 frames train; next 30 in-range measurements query frozen XYZ. '
                    'Capacity counters and single-run CPU time cover all 149 frames; P95 uses nearest rank.',
             runs=runs)
    args.out.parent.mkdir(exist_ok=True,parents=True)
    args.out.write_text(json.dumps(out,indent=2)+'\n',encoding='utf8')


if __name__=='__main__':
    main()
