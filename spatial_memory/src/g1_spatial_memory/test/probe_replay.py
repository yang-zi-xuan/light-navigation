"""Replay a G1 registered.npz with its measured body pose in an isolated ROS domain."""
import argparse
from array import array
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from diagnostic_msgs.msg import DiagnosticArray
from point_lio_enhance.msg import LioInfo
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from probe_live import StdioClient,metrics,usage
from probe_session import fixture_sole_feedback


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('archive',type=Path)
    ap.add_argument('output',type=Path)
    ap.add_argument('--sole-z-file',type=Path,help='NPY of measured map-frame sole_z_m at each archive pose; overrides archive field')
    args=ap.parse_args()
    if not os.getenv('ROS_DOMAIN_ID') or os.getenv('ROS_DOMAIN_ID')=='0' or os.getenv('ROS_LOCALHOST_ONLY')!='1':
        raise SystemExit('set an isolated ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1')
    data=np.load(args.archive,allow_pickle=False)
    xyz,offsets,st,base,orient=(data[k] for k in ('xyz','offsets','stamp_ns','base_xyz','quat_xyzw'))
    if args.sole_z_file:
        soles=np.load(args.sole_z_file,allow_pickle=False)
    elif 'sole_z_m' in data:
        soles=data['sole_z_m']
    else:
        ap.error('archive lacks measured sole_z_m; supply an aligned per-frame --sole-z-file from body FK')
    if soles.shape!=(len(st),) or not np.isfinite(soles).all():
        ap.error('sole_z_m requires one finite world-frame height per source pose')
    rclpy.init()
    n=rclpy.create_node('spatial_memory_replay_fixture')
    measured_soles={}
    fixture_sole_feedback(n,measured_soles.get)
    opts=[(Odometry,'/Odometry_to_base_link'),(LioInfo,'/point_lio_enhance/lio_info'),
          (PointCloud2,'/cloud_registered')]
    pubs=[n.create_publisher(t,name,qos_profile_sensor_data) for t,name in opts]
    diag=[]
    n.create_subscription(DiagnosticArray,'/spatial_memory/status',lambda d:diag.extend(
        {v.key:v.value for v in s.values} for s in d.status),qos_profile_sensor_data)
    def spin(dt):
        end=time.monotonic()+dt
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=min(.02,max(0,end-time.monotonic())))
    def publish(i,ns,valid=True,order=(0,1,2),badframe=False):
        measured_soles[int(ns)]=soles[i]
        od=Odometry()
        od.header.frame_id='map'
        od.header.stamp.sec,od.header.stamp.nanosec=divmod(int(ns),10**9)
        od.child_frame_id='g1_base_link'
        p,q=od.pose.pose.position,od.pose.pose.orientation
        p.x,p.y,p.z=map(float,base[i])
        q.x,q.y,q.z,q.w=map(float,orient[i])
        info=LioInfo()
        info.header=od.header
        info.tracking_valid=valid
        cloud=PointCloud2()
        cloud.header.frame_id='wrong_map' if badframe else 'map'
        cloud.header.stamp=od.header.stamp
        cloud.height=1
        cloud.width=int(offsets[i+1]-offsets[i])
        cloud.fields=[PointField(name=k,offset=j*4,datatype=PointField.FLOAT32,count=1)
                      for j,k in enumerate('xyz')]
        cloud.point_step=12
        cloud.row_step=12*cloud.width
        cloud.is_dense=True
        cloud.data=array('B',xyz[offsets[i]:offsets[i+1]].astype('<f4',copy=False).tobytes())
        for j in order:
            pubs[j].publish((od,info,cloud)[j])
    def box(client,**extra):
        return client.tool('get_region',center=[0,0,0],half_extent=[6.,6.,6.],limit=8,
                           **extra)[0]
    prefix=Path(get_package_prefix('g1_spatial_memory'))/'lib/g1_spatial_memory'
    node=client=None
    out=dict(archive_sha256=hashlib.sha256(args.archive.read_bytes()).hexdigest(),
             frames=int(len(st)),raw_points=int(len(xyz)),ros_domain=os.getenv('ROS_DOMAIN_ID'))
    try:
        spin(.5)
        assert all(n.count_publishers(name)==1 for _,name in opts), 'non-isolated input topics'
        node=subprocess.Popen([str(prefix/'spatial_memory_node'),'--ros-args','-p','lidar_visibility_enabled:=false'])
        client=StdioClient(prefix/'spatial_memory_mcp')
        spin(1)
        assert all(p.get_subscription_count() for p in pubs)
        start_wall=time.monotonic()
        start_ns=n.get_clock().now().nanoseconds
        lat=[]
        for i,dt in enumerate((st-st[0]).tolist()):
            spin(max(0,start_wall+dt/1e9-time.monotonic()))
            publish(i,start_ns+dt,order=((2,1,0),(0,2,1),(1,0,2))[i%3])
            if i and i%20==0:
                tick=time.monotonic()
                row=box(client)
                lat.append((time.monotonic()-tick)*1000)
                assert row['points'],row
        spin(.07)
        region=box(client)
        assert region['points'] and region['truncated'] and region['fresh'],region
        assert region['coverage']=='retained_samples_only_truncated' and region['counter_scope']=='whole_map_session'
        assert region['point_pool_limit']==8388608 and region['bucket_cap']==20
        assert region['stored_points']>=len(region['points']) and region['input_budget_skipped']==0
        p=region['points'][0]
        ref=dict(session=region['session'],id=p['id'])
        loc=client.tool('locate',frame='g1_base_link',**ref)[0]
        assert loc.get('point') and loc['fresh'],loc
        point=np.array([p['position'][k] for k in 'xyz'])
        i=int(np.argmin(abs((st-st[0])-(int(loc['pose_ns'])-start_ns))))
        q=orient[i,:3]
        delta=point-base[i]
        expected=delta+2*np.cross(q,np.cross(q,delta)-orient[i,3]*delta)
        actual=np.array([loc['point']['position'][k] for k in 'xyz'])
        err=float(np.linalg.norm(expected-actual))
        assert err<.00001,(err,expected,actual)
        dist=float(np.min(np.linalg.norm(xyz-point,axis=1)))
        assert dist < 1e-6,dist
        history=client.tool('get_history',**ref)[0]
        assert history['point_available'] and history['last_direct_ns']==p['last_direct_ns'],history
        missing_tf=client.tool('locate',frame='no_such_hand_frame',**ref)[0]
        bad_session=box(client,expected_session=str(int(region['session'])^1))
        bad_revision=box(client,expected_revision=str(int(region['revision'])+100))
        assert missing_tf['status']!='ok' and bad_session['status']!='ok' and bad_revision['status']!='ok'
        spin(.85)
        stalled=client.tool('locate',frame='g1_base_link',**ref)[0]
        assert not stalled['fresh'],stalled
        before=box(client)
        ns=n.get_clock().now().nanoseconds
        publish(i,ns,valid=False)
        spin(.09)
        rejected=box(client)
        assert not rejected['fresh'] or not rejected['points'],rejected
        # Fixed quantiles of in-range measured returns from the first scan, without
        # choosing flat-looking targets. Fits are over retained historical geometry.
        initial=xyz[:int(offsets[1])]
        distance=np.linalg.norm(initial[:,:2]-base[0,:2],axis=1)
        seeds=initial[(distance>=.5) & (distance<=4.) & (initial[:,2]>=soles[0]) & (initial[:,2]<=soles[0]+1.8)]
        assert len(seeds)>0, "no returns in the measured-foot cylinder"
        fits=[]
        for j in np.linspace(0,len(seeds)-1,12,dtype=int):
            query,_=client.tool('get_region',center=seeds[j].tolist(),half_extent=[.10]*3,
                                limit=128,fit_plane=True)
            fit=query['plane_fit']
            assert fit['scope']=='returned_samples_only' and fit['sample_count']==len(query['points'])
            fits.append(dict(center_m=seeds[j].tolist(),fit=fit))
        out['plane_fits']=fits
        out.update(region_budget={k:region[k] for k in ('coverage','counter_scope','point_pool_limit',
                          'stored_points','bucket_cap','coverage_reserve_rejected','pool_rejected')},
                   point_source_residual_m=dist,frame_conversion_residual_m=err,
                   received_region_count=len(region['points']),region_truncated=region['truncated'],
                   stale_status=stalled['status'],invalid_tracking_status=rejected['status'],
                   invalid_tracking_fresh=rejected['fresh'],missing_tf_status=missing_tf['status'],
                   mismatch_status=bad_session['status'],revision_status=bad_revision['status'],
                   tested_query_ms=metrics(lat),last_diag=diag[-1] if diag else {},
                   memory_proc_bytes=usage(node.pid),mcp_proc_bytes=usage(client.p.pid))
        out['passed']=True
    finally:
        if client:
            client.close()
        if node and node.poll() is None:
            node.send_signal(signal.SIGINT)
            node.wait(8)
        n.destroy_node()
        rclpy.shutdown()
        args.output.write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps(out))


if __name__=='__main__':
    main()
