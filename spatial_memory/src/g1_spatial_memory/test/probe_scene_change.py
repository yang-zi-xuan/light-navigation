"""Observe a removable foreground in front of a stationary robot using the installed ROS services.

Capture a background NPZ and its publisher metadata in the current LIO epoch.
Run 'mark' while the subject stands in front of the sensor, and 'follow' before
they leave. Geometry selects the foreground and a previously seen control.
No motion or camera clients are used.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import time

import numpy as np
from scipy.spatial import cKDTree
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from g1_spatial_memory.srv import GetHistory, GetRegion


def request(node, client, req):
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=3)
    if not future.done() or future.result() is None:
        raise TimeoutError(client.srv_name)
    return future.result()


def centres(points, count):
    keys, hits = np.unique(np.floor(points / .08).astype(np.int32), axis=0, return_counts=True)
    selected = []
    for k in keys[np.argsort(-hits)]:
        c = (k + .5) * .08
        if all(np.linalg.norm(c - other) > .12 for other in selected):
            selected.append(c)
            if len(selected) == count:
                break
    return selected


def mark(node, args):
    meta = json.loads(args.background.with_suffix('.json').read_text())
    old_source = meta['sources']['/cloud_registered'][1]
    bg = np.load(args.background)
    pose = np.median(bg['base_xyz'], axis=0)
    # The baseline is a separate full scan recording. Reject new LIO publishers.
    background = bg['xyz']
    background = background[np.isfinite(background).all(axis=1)]
    background = background[np.linalg.norm(background[:, :2] - pose[:2], axis=1) < 4.2]
    tree = cKDTree(background[::3])
    frames = []
    def receive(msg):
        xyz_fields = {v.name:(v.offset,v.datatype) for v in msg.fields}
        if msg.header.frame_id != 'map' or msg.is_bigendian or msg.height != 1 or any(xyz_fields.get(k)!=(i*4,7) for i,k in enumerate('xyz')):
            return
        xyz = np.ndarray((msg.width, 3), '<f4', msg.data, strides=(msg.point_step, 4)).copy()
        frames.append(xyz[np.isfinite(xyz).all(axis=1)])
    sub = node.create_subscription(PointCloud2, '/cloud_registered', receive, qos_profile_sensor_data)
    until = time.monotonic() + 4
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.2)
    pubs = node.get_publishers_info_by_topic('/cloud_registered')
    assert len(pubs)==1 and bytes(pubs[0].endpoint_gid).hex()==old_source and len(frames)>=10
    node.destroy_subscription(sub)
    scan = np.vstack(frames)
    local = scan - pose
    window = scan[(local[:,0]>.65)&(local[:,0]<3.2)&(abs(local[:,1])<1.8)&(local[:,2]>-.5)&(local[:,2]<.6)]
    dist = tree.query(window)[0]
    novel = window[dist>.18]
    if len(novel)<40:
        raise ValueError('insufficient new foreground returns in the measured window')
    stable = window[dist<.012]
    assert len(stable)>50
    client = node.create_client(GetRegion, '/spatial_memory/get_region')
    assert client.wait_for_service(timeout_sec=4)
    result = {'frames':len(frames),'novel_returns':len(novel),'source':old_source,'sets':{}}
    for label,points in [('foreground',novel), ('control',stable)]:
        rows = {}
        for c in centres(points, 12):
            req = GetRegion.Request()
            req.frame='map'
            req.center.x,req.center.y,req.center.z=map(float,c)
            req.half_extent.x=req.half_extent.y=req.half_extent.z=.045
            req.limit=100
            r = request(node,client,req)
            if r.status!='ok':
                continue
            if 'session' in result and result['session']!=str(r.session):
                raise ValueError('session changed')
            result['session']=str(r.session)
            candidates=[]
            for p in r.points:
                pos=[p.position.x,p.position.y,p.position.z]
                gap=tree.query(pos)[0]
                if (gap>.18 if label=='foreground' else gap<.012):
                    candidates.append((str(p.id),pos))
            for id_,pos in candidates[::max(1,len(candidates)//5)][:5]:
                rows[id_]=pos
        if len(rows)<5:
            raise ValueError('insufficient mapped '+label+' handles')
        result['sets'][label]=rows
    args.mark.write_text(json.dumps(result,indent=2))
    print('marked', {k:len(v) for k,v in result['sets'].items()}, flush=True)


def follow(node,args):
    data=json.loads(args.mark.read_text())
    client=node.create_client(GetHistory, '/spatial_memory/get_history')
    assert client.wait_for_service(timeout_sec=5)
    start=time.monotonic()
    ended={}
    samples=[]
    while time.monotonic()-start<args.seconds:
        counts={}
        for label,rows in data['sets'].items():
            status=Counter()
            for key in rows:
                if key not in ended:
                    req=GetHistory.Request()
                    req.session=int(data['session']);req.id=int(key);req.limit=4
                    res=request(node,client,req)
                    if str(res.session)!=data['session']:
                        raise ValueError('map session changed during test')
                    if not res.point_available and res.events:
                        ended[key]=res.events[-1].reason
                    status[ended.get(key,'available' if res.point_available else 'unknown')]+=1
                else:
                    status[ended[key]]+=1
            counts[label]=dict(status)
        samples.append(dict(seconds=round(time.monotonic()-start,2),sets=counts))
        args.output.write_text(json.dumps(dict(session=data['session'],samples=samples,terminal=ended),indent=2))
        time.sleep(.6)
    print(samples[-1])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode',choices=['mark','follow'])
    parser.add_argument('--background',type=Path,default=Path('verify/scene-no-panel.npz'))
    parser.add_argument('--mark',type=Path,default=Path('verify/human-ids.json'))
    parser.add_argument('--output',type=Path,default=Path('verify/human-history.json'))
    parser.add_argument('--seconds',type=float,default=60)
    args=parser.parse_args()
    rclpy.init();node=rclpy.create_node('spatial_change_observer')
    try:
        (mark if args.mode=='mark' else follow)(node,args)
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    main()
