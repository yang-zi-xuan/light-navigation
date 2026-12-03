"""A task-facing virtual forward view. Pixel locations apply only to this rendered map."""
import base64
import io

import numpy as np
from PIL import Image, ImageDraw

from body_kinematics import transform


def render_forward(scene):
    meta = dict(status='no_fresh_geometry', kind='virtual_base_forward',
                size=[640,400], horizontal_fov_deg=90, front_axis='+X', up_axis='+Z',
                anchors=[], source_points=len(scene['points']))
    if not scene.get('fresh') or not scene.get('base') or not scene['points']:
        return meta, None
    base = scene['base']
    matrix = transform(base['position'],base['orientation'])
    world = np.asarray(scene['points'],dtype=float)
    local = (world-matrix[:3,3]).dot(matrix[:3,:3])
    keep = np.all(np.isfinite(local),axis=1) & (local[:,0]>.12)
    world, local = world[keep], local[keep]
    u = np.rint(319.5-320*local[:,1]/local[:,0]).astype(int)
    v = np.rint(199.5-320*local[:,2]/local[:,0]).astype(int)
    keep = (u>=0)&(u<640)&(v>=0)&(v<400)
    world, local, u, v = world[keep], local[keep], u[keep], v[keep]
    if not len(u):
        meta['status']='empty_forward_view'
        return meta, None
    # Retain the closest measured return within each four-pixel square of this virtual view.
    order = np.argsort(local[:,0])
    _, visible = np.unique((v[order]//4)*160+u[order]//4, return_index=True)
    idx = order[visible]
    screen = Image.new('RGB',(640,400),(21,33,42))
    draw = ImageDraw.Draw(screen)
    for i in idx[np.argsort(-local[idx,0])]:
        depth = float(np.clip(local[i,0]/6.,0.,1.))
        color = (int(235-105*depth),int(225-64*depth),int(184+37*depth))
        x,y = int(u[i]),int(v[i])
        draw.rectangle((x-1,y-1,x+1,y+1),fill=color)
    # An anchor is an actual sample near an occupied tile centre, never a detected object.
    for row in range(3):
        for col in range(4):
            cell=idx[(u[idx]//160==col)&(np.minimum(v[idx]*3//400,2)==row)]
            if len(cell)<3:
                continue
            dist=(u[cell]-(col+.5)*160)**2+(v[cell]-(row+.5)*400/3)**2
            i=cell[np.argmin(dist)]
            x,y=int(u[i]),int(v[i])
            label=str(len(meta['anchors'])+1)
            draw.ellipse((x-3,y-3,x+3,y+3),outline=(255,126,60))
            tx,ty=min(x+4,615),max(y-13,0)
            draw.rectangle((tx,ty,tx+17,ty+12),fill=(32,40,45))
            draw.text((tx+2,ty),label,fill=(255,181,100))
            meta['anchors'].append(dict(label=label,view_pixel=[x,y],map_xyz=world[i].tolist(),
                                        base_xyz=local[i].round(5).tolist()))
    buf=io.BytesIO()
    screen.save(buf,format='PNG')
    meta.update(status='ok',visible_cells=len(idx),anchor_kind='measured_geometry_search_seeds')
    return meta, dict(type='image',mimeType='image/png',data=base64.b64encode(buf.getvalue()).decode('ascii'))
