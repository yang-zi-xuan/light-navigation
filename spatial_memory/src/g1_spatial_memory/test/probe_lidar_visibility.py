"""Exercise installed LiDAR visibility with isolated, time-stamped ROS fixtures in domain 184."""
import argparse
from array import array
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import time
import traceback

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from probe_session import Probe, set_stamp


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    assert os.getenv('ROS_DOMAIN_ID')=='184' and os.getenv('ROS_LOCALHOST_ONLY')=='1'
    rclpy.init()
    n=rclpy.create_node('lidar_visibility_fixture')
    p=Probe(n)
    qos=qos_profile_sensor_data
    body=n.create_publisher(String,'/spatial_memory/body',qos)
    result=dict(passed=False,ros_domain=184,source='isolated ROS fixture; endpoints are synthetic')
    proc=None
    try:
        p.spin(.4)
        assert not p.region_cli.service_is_ready()
        exe=Path(get_package_prefix('g1_spatial_memory'))/'lib/g1_spatial_memory/spatial_memory_node'
        proc=subprocess.Popen([str(exe),'--ros-args','-p','capacity:=4096','-p','cloud_topic:=/cloud_registered',
            '-p','visibility_lidar_frame:=fixture_lidar','-p','fresh_s:=4.0'])
        p.wait(lambda: body.get_subscription_count() and
               p.cloud.get_subscription_count() and p.region_cli.service_is_ready(),'missing production subscription')
        session=p.region().session
        clock=n.get_clock()
        epoch=clock.now().nanoseconds
        steps=0

        def tick(returns, clock_error=0, shifted=0., with_tf=True, self_arm=False):
            nonlocal steps
            t=epoch+steps*100000000;steps+=1
            if with_tf:
                h=TransformStamped();set_stamp(h,t,'map');h.child_frame_id='fixture_lidar'
                h.transform.translation.x=shifted;h.transform.rotation.w=1.
                p.tf.sendTransform(h)
            segs=[dict(a=[0.,1.,0.],b=[0.,1.,.15],radius_m=.04,kind=k)
                  for k in ('arm',)*12+('leg','leg','head','trunk','hand','hand')]
            if self_arm:
                segs[0].update(a=[.6,0.,0.],b=[.7,0.,.1])
            body.publish(String(data=json.dumps(dict(schema_version=1,status='ok',frame='map',fresh=True,
                session=str(session),pose_ns=str(t),joint_ns=str(t+clock_error),sole_z_m=-.8,segments=segs))))
            p.pair(t)
            if returns:
                c=PointCloud2();set_stamp(c,t)
                c.height=1;c.width=len(returns);c.point_step=12;c.row_step=12*c.width
                c.fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,k in enumerate('xyz')]
                c.data=array('B',b''.join(struct.pack('<fff',*r) for r in returns));p.cloud.publish(c)
            p.spin(max(.04,min(.15,(epoch+steps*100000000-clock.now().nanoseconds)/1e9)))
            return t

        def patch(r):
            return [(r,0.,0.)]+[(r,u*.004*r,v*.004*r) for u in (-1,1) for v in (-1,1)]

        for _ in range(6):tick(patch(2.))
        pts=p.region().points
        target=next(row for row in pts if abs(row.position.x-2.)<1e-4 and
                    abs(row.position.y)+abs(row.position.z)<1e-4)
        ref=(session,target.id)
        original=target.last_direct_ns
        for _ in range(8):tick(patch(1.1))
        row=p.locate(ref).point
        assert row.visibility=='occluded' and row.last_direct_ns==original,(row.visibility,original,row.last_direct_ns)
        result['shadowed_first_id']=str(target.id)
        for _ in range(9):tick(patch(3.),clock_error=300000000)
        assert p.history(ref).point_available,'bad joint source time cleared target'
        for i in range(10):tick(patch(3.),shifted=(i%2)*.04)
        assert p.history(ref).point_available,'moving sensor cleared target'
        for _ in range(8):tick([(3.,0.,0.)])
        assert p.history(ref).point_available,'sparse echo cleared target'
        for _ in range(10):tick(patch(3.),self_arm=True)
        assert p.history(ref).point_available,'body shadow cleared target'
        for _ in range(28):tick(patch(3.))
        history=p.history(ref)
        assert not history.point_available and any(e.reason=='cleared' for e in history.events),str(history)
        p.spin(1.1)
        stats=p.diags[-1]
        result.update(passed=True,diagnostics={k:v for k,v in stats.items() if k.startswith('lidar_')},
            original_last_direct_ns=str(original),terminal_events=[dict(reason=e.reason,stamp_ns=str(e.stamp_ns))
            for e in history.events],protected=['foreground_shadow','stale_joint_time','sensor_motion','sparse','self_shadow'])
    except Exception:
        result['failure']=traceback.format_exc()
        if p.diags: result['last_diagnostics']={k:v for k,v in p.diags[-1].items() if k.startswith('lidar_')}
        raise
    finally:
        if proc is not None and proc.poll() is None:
            proc.send_signal(signal.SIGINT);proc.wait(timeout=8)
        n.destroy_node();rclpy.shutdown()
        args.output.write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result))


if __name__=='__main__': main()
