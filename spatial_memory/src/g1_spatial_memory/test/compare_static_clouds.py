"""Compare local vertical-plane scatter in two finished XYZ maps without pose ground truth."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def cloud(path):
    if path.suffix.lower() == '.f32':
        return np.memmap(path, dtype='<f4', mode='r').reshape(-1, 3)
    fields = {}
    with path.open('rb') as stream:
        for _ in range(40):
            line = stream.readline(2048).decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            key, *values = line.split()
            fields[key] = values
            if key == 'DATA':
                break
        offset = stream.tell()
    names = fields['FIELDS']
    if (fields['DATA'] != ['binary'] or len(set(names)) != len(names) or
            any(fields[k] != [v]*len(names) for k,v in [('SIZE','4'),('TYPE','F'),('COUNT','1')]) or
            names[:3] != ['x','y','z']):
        raise ValueError('expected binary PCD with leading XYZ and scalar float32 fields')
    n = int(fields['POINTS'][0])
    if path.stat().st_size != offset + 4*n*len(names):
        raise ValueError('PCD payload length differs from its header')
    return np.memmap(path, dtype='<f4', mode='r', offset=offset, shape=(n,len(names)))[:, :3]


def scan(path):
    data = cloud(path)
    rng = np.random.default_rng(73943)
    # Use separate point IDs for region selection and measurement. Uniformly
    # sample eligible spatial cells so the densest wall does not dominate.
    indices = np.sort(rng.choice(len(data), min(len(data), 2_000_000), replace=False))
    rng.shuffle(indices)
    a, b = (np.ascontiguousarray(data[i]) for i in np.array_split(indices, 2))
    a, b = (x[np.isfinite(x).all(axis=1)] for x in (a,b))
    if len(a)<100 or len(b)<100:
        raise ValueError('too few valid coordinates')
    cells, counts = np.unique(np.floor(a/.4).astype(np.int32), axis=0, return_counts=True)
    cells = cells[counts>=30]
    rng.shuffle(cells)
    train, test = cKDTree(a), cKDTree(b)
    rows, tested = [], 0
    for cell in cells:
        center = (cell+.5)*.4
        ids = train.query_ball_point(center,.35)
        if len(ids)<40:
            continue
        local = a[ids]
        center = np.median(local, axis=0)
        # Recenter at the median of points in this neighbourhood. Keep distinct
        # patches at least one diameter apart, independent of test residuals.
        if any(np.linalg.norm(center-row['center_m'])<.36 for row in rows):
            continue
        pts = a[train.query_ball_point(center,.18)].astype(float)
        if len(pts)<32:
            continue
        tested += 1
        origin=pts.mean(axis=0)
        values, vectors = np.linalg.eigh(np.cov((pts-origin).T))
        n=vectors[:,0]
        if abs(n[2])>.35 or values[1]<.040**2 or values[0]>.055*values[1]:
            continue
        val=b[test.query_ball_point(center,.18)].astype(float)
        if len(val)<24:
            continue
        residual=(val-origin)@n
        width=float(np.diff(np.percentile(residual,[5,95]))[0]*1000)
        rows.append(dict(center_m=center.tolist(),normal=n.tolist(),count=len(val),
                         fit_width90_mm=round(float(np.diff(np.percentile((pts-origin)@n,[5,95]))[0]*1000),3),
                         width90_mm=round(width,3)))
        if len(rows)==100:
            break
    with path.open('rb') as stream:
        digest=hashlib.file_digest(stream,'sha256').hexdigest()
    strata={}
    for threshold in (15,25,38):
        widths=[row['width90_mm'] for row in rows if row['fit_width90_mm']<=threshold]
        strata[str(threshold)]=dict(count=len(widths),held_median_mm=round(float(np.median(widths)),3) if widths else None)
    return dict(filename=path.name,sha256=digest,points=len(data),fit_width_strata_mm=strata,
                sampled_extent_m=np.ptp(a,axis=0).tolist(),eligible_cells=len(cells),
                fit_neighbourhoods_tested=tested,patches=len(rows),
                width90_mm_p10_median_p90=np.round(np.percentile(
                    [r['width90_mm'] for r in rows],[10,50,90]),3).tolist() if rows else None,
                rows=rows)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('clouds',nargs='+',type=Path)
    args=parser.parse_args()
    out=[scan(path) for path in args.clouds]
    args.output.parent.mkdir(exist_ok=True,parents=True)
    args.output.write_text(json.dumps(dict(method='Disjoint point samples in each file, 18 cm radius, vertical planes selected on training data. Patch counts and sites differ between scenes. No timestamps or absolute truth.',clouds=out),indent=2),encoding='utf8')
    for row in out:
        print({k:v for k,v in row.items() if k!='rows'})
