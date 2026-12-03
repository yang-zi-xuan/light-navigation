"""Read-only capture of LIO registered returns, native accumulation, base pose and tracking."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from point_lio_enhance.msg import LioInfo


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    parser.add_argument('--seconds',type=float,default=32.)
    args=parser.parse_args()
    if not 5<=args.seconds<=60:
        parser.error('duration must be 5..60 s')
    if args.output.exists():
        parser.error('capture output already exists')
    rclpy.init()
    node=rclpy.create_node('lio_memory_registration_recorder')
    streams={k:{} for k in ('registered','accum','pose','info')}
    arrival=[]
    sources={}
    topics={'registered':'/cloud_registered','accum':'/cloud_accumulated','pose':'/Odometry_to_base_link',
            'info':'/point_lio_enhance/lio_info'}
    def receive(kind,m):
        if m.header.frame_id!='map':
            raise ValueError('expected map coordinates')
        t=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        if t in streams[kind]:
            raise ValueError('duplicate stamp on '+kind)
        if kind in ('registered','accum'):
            fields={v.name:(v.offset,v.datatype,v.count) for v in m.fields}
            if (m.is_bigendian or m.height!=1 or m.row_step!=m.width*m.point_step or m.width>90000 or
                    any(fields.get(k)!=(i*4,7,1) for i,k in enumerate('xyz'))):
                raise ValueError('unexpected cloud layout')
            value=np.ndarray((m.width,3),dtype='<f4',buffer=m.data,strides=(m.point_step,4)).copy()
        elif kind=='pose':
            if m.child_frame_id!='g1_base_link':
                raise ValueError('unexpected child frame')
            p=m.pose.pose.position;q=m.pose.pose.orientation
            value=([p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
        else:
            value=(m.tracking_valid,m.lidar_valid_points,m.lidar_update_batches)
        streams[kind][t]=value
        arrival.append((kind,t,time.monotonic_ns()))
    for k,t in [('registered',PointCloud2),('accum',PointCloud2),('pose',Odometry),('info',LioInfo)]:
        node.create_subscription(t,topics[k],lambda msg,k=k: receive(k,msg),qos_profile_sensor_data)
    start=time.monotonic()
    until=start
    while time.monotonic()-start<args.seconds:
        rclpy.spin_once(node,timeout_sec=.05)
        if time.monotonic()>=until:
            for k,topic in topics.items():
                pubs=[(ep.node_name,bytes(ep.endpoint_gid).hex()) for ep in node.get_publishers_info_by_topic(topic)]
                if len(pubs)>1 or (k in sources and pubs and sources[k]!=pubs):
                    raise ValueError('multiple/changing sources: '+topic)
                if pubs:sources[k]=pubs
            until+=.5
    node.destroy_node();rclpy.shutdown()
    raw,pose,info,acc=(streams[k] for k in ('registered','pose','info','accum'))
    stamps=sorted(t for t in raw.keys()&pose.keys()&info.keys() if info[t][0])
    ats=sorted(set(acc)&set(stamps))
    if len(stamps)<30 or len(ats)<20: raise ValueError('insufficient paired source data')
    def offsets(rows): return np.r_[0,np.cumsum([len(v) for v in rows])].astype('<i8')
    xyz=[raw[t] for t in stamps]; ref=[acc[t] for t in ats]
    np.savez_compressed(args.output,xyz=np.concatenate(xyz),offsets=offsets(xyz),stamp_ns=np.asarray(stamps),
                base_xyz=np.array([pose[t][0] for t in stamps]),quat_xyzw=np.array([pose[t][1] for t in stamps]),
                info_lidar_valid_points=np.array([info[t][1] for t in stamps]),
                info_lidar_update_batches=np.array([info[t][2] for t in stamps]),
                accum_xyz=np.concatenate(ref),accum_offsets=offsets(ref),accum_stamp_ns=np.asarray(ats))
    evidence=dict(topics=topics,sources=sources,frames=len(stamps),accum_frames=len(ats),
                  xyz_count=sum(map(len,xyz)),accum_count=sum(map(len,ref)),start_ns=str(stamps[0]),end_ns=str(stamps[-1]),
                  sha256=hashlib.sha256(args.output.read_bytes()).hexdigest(),arrival=arrival)
    args.output.with_suffix('.json').write_text(json.dumps(evidence,indent=2)+'\n')
    print({k:v for k,v in evidence.items() if k not in ('arrival','sources','topics')})

if __name__=='__main__':
    main()
