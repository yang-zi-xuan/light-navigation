"""Measure a frozen measured-point selection against independent initial-scan ROIs."""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from analyze_lio_walls import wall_patches


def read_pcd(path):
    dtype=np.dtype([('xyz','<f4',(3,)),('source','<u4'),('frame','<u4'),('role','u1')])
    with path.open('rb') as f:
        while True:
            line=f.readline()
            if not line:raise ValueError('missing PCD data')
            if line.strip()==b'DATA binary':break
        return np.fromfile(f,dtype)


def width(x):
    return round(float(np.diff(np.percentile(x,[5,95]))[0]*1000),3) if len(x)>4 else None


def roi_metrics(xyz,role,center,normal):
    # Project onto a common tangent grid for areal coverage. Input points are
    # never projected or edited in the reconstruction.
    t=np.cross(normal,np.eye(3)[np.argmin(abs(normal))]);t/=np.linalg.norm(t)
    uv=(xyz-center) @ np.column_stack((t,np.cross(t,normal)))
    h=(xyz-center) @ normal
    stable=role==1
    def cells(mask):
        return len(np.unique(np.floor(uv[mask]/.02).astype(np.int32),axis=0))
    raw_cells=cells(np.ones(len(xyz),dtype=bool))
    kept_cells=cells(stable)
    return dict(center=np.round(center,5).tolist(),normal=np.round(normal,6).tolist(),
                raw_points=len(xyz),stable=int(stable.sum()),raw_width90_mm=width(h),
                selected_width90_mm=width(h[stable]),raw_cells_2cm=raw_cells,selected_cells_2cm=kept_cells,
                coverage=round(kept_cells/max(raw_cells,1),4),
                selected_vs_raw_median_mm=round(float((np.median(h[stable])-np.median(h))*1000),3) if any(stable) else None)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('archive',type=Path)
    ap.add_argument('prefix',type=Path)
    ap.add_argument('output',type=Path)
    ap.add_argument('--panel-reference',type=Path)
    args=ap.parse_args()
    rows=read_pcd(Path(str(args.prefix)+'-classified.pcd'))
    with np.load(args.archive,allow_pickle=False) as d:
        assert np.array_equal(d['xyz'][rows['source']],rows['xyz'])
        assert np.array_equal(np.searchsorted(d['offsets'][1:],rows['source'],side='right'),rows['frame'])
        origin=d['base_xyz'][0]
    start=rows['frame'].min()
    patches=[(c+origin,n) for c,n in wall_patches(rows['xyz'][rows['frame'] < start+15]-origin)]
    target=rows[rows['role']!=3]
    tree=cKDTree(target['xyz'])
    evaluated=[]
    for c,n in patches:
        ix=tree.query_ball_point(c,.18)
        if len(ix)>=20:
            evaluated.append(roi_metrics(target['xyz'][ix],target['role'][ix],c,n))
    result=dict(scope='ROI centres/normals frozen from first 15 raw scans, unchanged 18 cm sphere, final third evaluated. Coverage uses unique occupied tangent cells of 2 cm.',
                source_indices_and_frame_numbers_verified=True,patches=evaluated)
    if args.panel_reference:
        ref=json.loads(args.panel_reference.read_text())
        n,t=np.array(ref['plane_n']),np.array(ref['tangent'])
        info=ref['changes'][0]
        c=np.array(info['map_xyz'])
        xyz=target['xyz']
        u=(xyz-c)@t
        z=xyz[:,2]-c[2]
        h=xyz@n-ref['plane_d']
        panel={}
        for name,lo,hi in [('panel_interior',-.07,.07),('wall_adjacent',-.30,-.18),('edge_left',-.18,-.10)]:
            mask=(u>lo)&(u<hi)&(abs(z)<.09)&(abs(h)<.075)
            chosen=mask&(target['role']==1)
            r=roi_metrics(xyz[mask],target['role'][mask],c,n)
            r['raw_h_median_mm']=round(float(np.median(h[mask])*1000),3) if np.any(mask) else None
            r['selected_h_median_mm']=round(float(np.median(h[chosen])*1000),3) if np.any(chosen) else None
            panel[name]=r
        result['historical_panel']=panel
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2),encoding='utf8')
    print([(r['raw_width90_mm'],r['selected_width90_mm'],r['coverage']) for r in evaluated])
    if args.panel_reference:print(panel)


if __name__=='__main__':main()
