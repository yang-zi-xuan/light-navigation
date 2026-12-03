"""Replay the same live registered clouds through the production selectors and 25-point pool.

The sibling JSON from record_lio_registration.py contains actual receipt order.
Each profile exports per-source-frame admissions and the points retained at the end.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import tempfile

import numpy as np


def encode(archive, report, events_path, native_primary=False):
    stamps=archive['stamp_ns']
    native_stamps=archive['accum_stamp_ns']
    arrival={(k,int(t)):int(receipt) for k,t,receipt in report['arrival']}
    events=[]
    for i,t in enumerate(stamps):
        inputs=('pose','info') if native_primary else ('registered','pose','info')
        ready=max(arrival[k,int(t)] for k in inputs)
        events.append((ready,'R',i,int(t)))
    for i,t in enumerate(native_stamps):
        events.append((arrival['accum',int(t)],'A',i,int(t)))
    with events_path.open('wb') as f:
        f.write(struct.pack('<4sII',b'LSP1',len(stamps),len(events)))
        for _,kind,i,t in sorted(events):
            f.write(struct.pack('<cq',kind.encode('ascii'),t))
            prefix='accum_' if kind=='A' else ''
            if kind=='R':
                pose=[*archive['base_xyz'][i],*archive['quat_xyzw'][i]]
                f.write(struct.pack('<I7d',i,*pose))
                if native_primary:
                    f.write(struct.pack('<I',0))
                    continue
            lo,hi=archive[prefix+'offsets'][i:i+2]
            rows=archive[prefix+'xyz'][lo:hi]
            f.write(struct.pack('<I',len(rows)))
            f.write(rows.astype('<f4',copy=False).tobytes())
    return len(stamps)


def convert(bin_path, dest, frames):
    rows=[None]*frames
    with bin_path.open('rb') as f:
        for _ in range(frames):
            i,n=struct.unpack('<II',f.read(8))
            if i>=frames or rows[i] is not None:
                raise ValueError('bad output index')
            rows[i]=np.frombuffer(f.read(12*n),dtype='<f4').reshape(n,3)
        if f.read(1):
            raise ValueError('trailing output')
    offsets=np.r_[0,np.cumsum([len(r) for r in rows])].astype('<i8')
    np.savez(dest,xyz=np.concatenate(rows),offsets=offsets)
    return int(offsets[-1])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive',type=Path)
    parser.add_argument('executable',type=Path)
    parser.add_argument('dest',type=Path)
    args=parser.parse_args()
    args.dest.mkdir(exist_ok=True,parents=True)
    source_report=json.loads(args.archive.with_suffix('.json').read_text(encoding='utf8'))
    result=dict(archive_sha256=hashlib.sha256(args.archive.read_bytes()).hexdigest(),modes={})
    if result['archive_sha256']!=source_report['sha256']: raise ValueError('archive checksum mismatch')
    with tempfile.TemporaryDirectory(dir=args.dest) as tmp:
        tmp=Path(tmp)
        with np.load(args.archive,allow_pickle=False) as f:
            archive={k:f[k] for k in f.files}
        frames=encode(archive,source_report,tmp/'events.bin')
        encode(archive,source_report,tmp/'native.bin',native_primary=True)
        del archive
        for mode in ('off','on','native'):
            selected,pool=tmp/'selected.bin',tmp/'pool.bin'
            run=subprocess.run([str(args.executable.resolve()),mode,str(tmp/('native.bin' if mode=='native' else 'events.bin')),str(selected),str(pool)],
                               capture_output=True,text=True)
            if run.returncode: raise RuntimeError(run.stderr)
            counters=json.loads(run.stdout)
            assert convert(selected,args.dest/(mode+'-selected.npz'),frames)==counters['selected']
            assert convert(pool,args.dest/(mode+'-pool.npz'),frames)==counters['stored_points']
            result['modes'][mode]=counters
    (args.dest/'counters.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf8')
    print(json.dumps(result))


if __name__=='__main__':
    main()
