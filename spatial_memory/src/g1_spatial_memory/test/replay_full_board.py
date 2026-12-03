"""Compare full-pool new-cell admission on a real snapshot and board recording."""
import argparse
import hashlib
import json
from pathlib import Path
import platform
import struct
import subprocess
import tempfile
import numpy as np

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def main():
    a=argparse.ArgumentParser(description=__doc__)
    for key in ('executable','snapshot','archive','plane','roi','output'):
        a.add_argument(key,type=Path)
    args=a.parse_args()
    plane=json.loads(args.plane.read_text())['plane']
    rois=[q['center'] for q in json.loads(args.roi.read_text())['queries']]
    report=dict(snapshot_sha256=digest(args.snapshot),archive_sha256=digest(args.archive),
                platform=platform.platform(),architecture=platform.machine(),executable_sha256=digest(args.executable),
                scope='C++17 offline replay. Snapshot XYZ only. Seed source identities, age, supports and visibility were unavailable. Real board ROI in map, 7cm boxes and 25mm plane distance.',
                profiles={})
    with np.load(args.archive) as f: archive={k:f[k] for k in f.files}
    with tempfile.TemporaryDirectory() as tmp:
        for source in ('registered','native'):
            prefix='accum_' if source=='native' else ''
            stamps=archive[prefix+'stamp_ns']; offsets=archive[prefix+'offsets'];xyz=archive[prefix+'xyz']
            poses={int(t):v for t,v in zip(archive['stamp_ns'],archive['base_xyz'])}
            paired=[(i,int(t)) for i,t in enumerate(stamps) if int(t) in poses]
            with (Path(tmp)/'events').open('wb') as out:
                out.write(struct.pack('<Iq9dI',len(paired),paired[0][1],*poses[paired[0][1]],
                                      *plane['center'],*plane['normal'],len(rois)))
                out.write(np.asarray(rois,dtype='<f8').tobytes())
                for i,t in paired:
                    frame=xyz[offsets[i]:offsets[i+1]].astype('<f4',copy=False)
                    out.write(struct.pack('<q3dI',t,*poses[t],len(frame)))
                    out.write(frame.tobytes())
            for mode in ('off','on'):
                raw=subprocess.check_output([str(args.executable.resolve()),mode,str(args.snapshot),str(Path(tmp)/'events')])
                report['profiles'][source+'_'+mode]=json.loads(raw)
    args.output.write_text(json.dumps(report,indent=2)+'\n',encoding='utf8')
    print(json.dumps(report['profiles']))
if __name__=='__main__':main()
