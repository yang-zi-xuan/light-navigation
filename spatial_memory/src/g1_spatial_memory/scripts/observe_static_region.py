#!/usr/bin/env python3
"""Record fresh registered XYZ inside a map AABB. Each accepted scan has an exact
LIO health, odometry and map-session pose match. With --capture-only, run
stable_surface.py OUTPUT/capture.npz PREFIX later on another computer.

The output directory must be new. Captures from different sessions cannot be
compared in map coordinates without independently verifying their registration.
"""
import argparse
import gc
from functools import partial
import hashlib
import json
import os
from pathlib import Path
import tempfile
import time

import numpy as np


TOPICS = {'cloud':'/cloud_registered', 'odom':'/Odometry_to_base_link',
          'health':'/point_lio_enhance/lio_info', 'session':'/spatial_memory/pose'}
MAX_SOURCE_AGE_NS = 1_000_000_000
MAX_SCANS = 1200
MAX_CLOUD_POINTS = 90000


def signature(node):
    result = {}
    for stream, topic in TOPICS.items():
        pubs = node.get_publishers_info_by_topic(topic)
        if len(pubs) > 1:
            raise ValueError('multiple publishers on '+topic)
        if not pubs:
            return None
        p = pubs[0]
        result[stream] = {'node':p.node_name, 'namespace':p.node_namespace,
                          'endpoint_gid':bytes(p.endpoint_gid).hex()}
    producers = {(result[k]['node'],result[k]['namespace']) for k in ('cloud','odom','health')}
    if len(producers) != 1:
        raise ValueError('cloud, odometry and tracking health have different LIO publishers')
    return result


def pose_array(p):
    v = [p.position.x,p.position.y,p.position.z,
         p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]
    if not np.isfinite(v).all() or abs(np.linalg.norm(v[3:])-1)>.01:
        raise ValueError('invalid pose')
    return v


def clip_cloud(msg,box):
    fields = {f.name:(f.offset,f.datatype,f.count) for f in msg.fields}
    if (msg.height!=1 or msg.is_bigendian or msg.width>MAX_CLOUD_POINTS or
            msg.point_step<12 or msg.point_step>128 or msg.row_step!=msg.width*msg.point_step or
            len(msg.data)!=msg.row_step or
            any(fields.get(c)!=(4*i,7,1) for i,c in enumerate('xyz'))):
        raise ValueError('unexpected registered cloud layout')
    if not msg.width:
        return np.empty((0,3),dtype='<f4'),np.empty(0,dtype='<u4')
    xyz = np.ndarray((msg.width,3),dtype='<f4',buffer=msg.data,strides=(msg.point_step,4))
    idx = np.flatnonzero(((xyz>=box[:3]) & (xyz<=box[3:])).all(axis=1)).astype('<u4')
    return xyz[idx],idx


def capture(node, types, spin, opts):
    from rclpy.qos import qos_profile_sensor_data
    box = np.asarray(opts.box)
    samples = {s:{} for s in TOPICS}
    start_ns = None
    session = None
    used_points = 0
    expired = dict.fromkeys(TOPICS,0)

    def callback(stream,msg):
        nonlocal session, used_points
        t = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if start_ns is None or t<start_ns:
            return
        age = node.get_clock().now().nanoseconds-t
        if age < -50_000_000:
            raise ValueError('future timestamp on '+TOPICS[stream])
        if age > MAX_SOURCE_AGE_NS:
            expired[stream]+=1
            return
        if msg.header.frame_id!='map':
            raise ValueError('unexpected frame on '+TOPICS[stream])
        history = samples[stream]
        if history and t<=next(reversed(history)):
            raise ValueError('non-increasing timestamp on '+TOPICS[stream])
        if len(history)>=MAX_SCANS:
            raise ValueError('scan budget exceeded')
        if stream=='cloud':
            xyz,idx = clip_cloud(msg,box)
            used_points+=len(idx)
            if used_points>opts.max_points:
                raise ValueError('ROI point limit exceeded; shorten the window or narrow the box')
            history[t]=(xyz,idx)
        elif stream=='session':
            value=int(msg.session)
            if (not value or (opts.expected_session is not None and value!=opts.expected_session)
                    or (session is not None and value!=session)):
                raise ValueError('map session mismatch')
            session=value
            history[t]=pose_array(msg.pose)
        elif stream=='odom':
            if msg.child_frame_id!='g1_base_link':
                raise ValueError('unexpected odometry child')
            history[t]=pose_array(msg.pose.pose)
        else:
            if not msg.tracking_valid:
                raise ValueError('LIO tracking lost during observation')
            history[t]=True

    for stream,topic in TOPICS.items():
        node.create_subscription(types[stream],topic,partial(callback,stream),qos_profile_sensor_data)
    deadline=time.monotonic()+8
    sources=signature(node)
    while sources is None and time.monotonic()<deadline:
        spin(node,timeout_sec=.1)
        sources=signature(node)
    if sources is None:
        raise RuntimeError('no unique live publisher for each required stream')
    start_ns=node.get_clock().now().nanoseconds
    end=time.monotonic()+opts.seconds
    check=time.monotonic()+.4
    while time.monotonic()<end:
        spin(node,timeout_sec=.05)
        if time.monotonic()>=check:
            if signature(node)!=sources:raise RuntimeError('ROS publisher set changed')
            check=time.monotonic()+.4
    if signature(node)!=sources:raise RuntimeError('ROS publisher set changed at end')
    now=node.get_clock().now().nanoseconds
    stamps=sorted(set.intersection(*(set(v) for v in samples.values())))
    if len(stamps)<9 or stamps[0]-start_ns>MAX_SOURCE_AGE_NS or not 0<=now-stamps[-1]<=MAX_SOURCE_AGE_NS:
        raise RuntimeError('insufficient fresh matched scans spanning the observation')
    if max(np.diff(stamps))>MAX_SOURCE_AGE_NS:
        raise RuntimeError('matched scan continuity expired')
    for t in stamps:
        if samples['odom'][t]!=samples['session'][t]:
            raise RuntimeError('accepted map pose differs from paired LIO odometry')
    rows=[samples['cloud'][t] for t in stamps]
    poses=np.asarray([samples['odom'][t] for t in stamps])
    packed=dict(xyz=np.concatenate([v[0] for v in rows]),scan_index=np.concatenate([v[1] for v in rows]),
                offsets=np.r_[0,np.cumsum([len(v[1]) for v in rows],dtype='<i8')],
                stamp_ns=np.asarray(stamps,dtype='<i8'),base_xyz=poses[:,:3],quat_xyzw=poses[:,3:],
                session=np.asarray(str(session)),box_m=box)
    report=dict(session=str(session),frame='map',sources=sources,topics=TOPICS,box_m=opts.box,
                start_source_ns=str(stamps[0]),end_source_ns=str(stamps[-1]),frames=len(stamps),
                observed_counts={s:len(v) for s,v in samples.items()},expired_messages=expired,
                max_input_points=opts.max_points,points=len(packed['xyz']),requested_seconds=opts.seconds,
                acquisition='new registered returns with matching LIO health, odometry and accepted session pose')
    return packed,report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path,help='new output directory')
    parser.add_argument('--box',type=float,nargs=6,required=True,metavar=('xmin','ymin','zmin','xmax','ymax','zmax'))
    parser.add_argument('--seconds',type=float,default=10,help='acquisition duration, 3 to 45 seconds')
    parser.add_argument('--max-points',type=int,default=120000,help='fail above this ROI input count, maximum 400000')
    parser.add_argument('--expected-session',type=int,help='required live uint64 map session when using an earlier map AABB')
    parser.add_argument('--capture-only',action='store_true',help='save NPZ for later classification with stable_surface.py')
    opts=parser.parse_args()
    box=np.asarray(opts.box)
    if (not np.isfinite(box).all() or (box[:3]>=box[3:]).any() or not 3<=opts.seconds<=45 or
            not 1<=opts.max_points<=400000 or
            (opts.expected_session is not None and not 1<=opts.expected_session<2**64)):
        parser.error('invalid map AABB, time, point budget or session')
    path=opts.output.resolve()
    if path.exists():parser.error('output already exists')
    path.parent.mkdir(parents=True,exist_ok=True)
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from point_lio_enhance.msg import LioInfo
    from g1_spatial_memory.msg import MemoryPose
    rclpy.init(args=[])
    node=rclpy.create_node('static_region_observer_'+str(os.getpid()))
    try:
        data,report=capture(node,dict(cloud=PointCloud2,odom=Odometry,health=LioInfo,session=MemoryPose),rclpy.spin_once,opts)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    gc.collect()
    with tempfile.TemporaryDirectory(prefix='.'+path.name+'-',dir=path.parent) as tmp:
        work=Path(tmp)
        np.savez_compressed(work/'capture.npz',**data)
        report['capture_sha256']=hashlib.sha256((work/'capture.npz').read_bytes()).hexdigest()
        if not opts.capture_only:
            from stable_surface import STABLE,build_surface_layers,counts,write_pcd
            xyz=data['xyz']
            frames=np.repeat(np.arange(len(data['stamp_ns']),dtype='<u4'),np.diff(data['offsets']))
            src=np.arange(len(xyz),dtype='<u4')
            classes,model=build_surface_layers(xyz,data['stamp_ns'][frames])
            write_pcd(work/'classified.pcd',xyz,src,frames,classes)
            keep=classes==STABLE
            write_pcd(work/'stable.pcd',xyz[keep],src[keep],frames[keep],classes[keep])
            report.update(status='ok' if np.any(keep) else 'undetermined',class_counts=counts(classes),
                          model=model,source_index='row in capture.npz; scan_index gives original row within ROS frame')
        else:
            report['status']='recorded'
        # Linux reports this observer's lifetime high-water mark in KiB. Other
        # processes, including ros2 run and the live map, are outside its scope.
        status_file=Path('/proc/self/status')
        if status_file.is_file():
            high_water=next(line for line in status_file.read_text().splitlines() if line.startswith('VmHWM:'))
            report['observer_peak_rss_kib']=int(high_water.split()[1])
        (work/'report.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        # Publish complete immutable files with a final directory rename. All successful
        # outputs are populated directories, so concurrent writers cannot replace each other.
        if path.exists():raise FileExistsError(path)
        work.rename(path)
    print(json.dumps(report,separators=(',',':')))

if __name__=='__main__':
    main()
