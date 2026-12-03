"""Exercise the compiled depth, body mask, memory and ROS query path in an isolated local DDS domain."""
from argparse import ArgumentParser
from array import array
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from g1_spatial_memory.srv import GetHistory, GetRegion, Locate
from nav_msgs.msg import Odometry
from point_lio_enhance.msg import LioInfo
from probe_session import fixture_sole_feedback
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2, PointField
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

PARAMS = """spatial_memory:
  ros__parameters:
    capacity: 256
    depth_enabled: true
    depth_geometry_verified: true
    depth_optical_frame: fixture_optical
    depth_unit_m: 0.001
    depth_sample_budget: 16
    body_model_verified: true
    body_sphere_links: [fixture_hand]
    body_spheres_xyzr: [0.0, 0.0, 0.0, 0.015]
    body_required_joints: [fixture_wrist]
    body_sweep_padding_m: 0.002
"""


def main():
    ap = ArgumentParser(description=__doc__)
    ap.add_argument('output', type=Path)
    args = ap.parse_args()
    domain = os.getenv('ROS_DOMAIN_ID', '')
    if not domain.isdigit() or int(domain) == 0 or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        ap.error('requires an isolated nonzero ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1')
    rclpy.init()
    n = rclpy.create_node('spatial_memory_depth_fixture')
    fixture_sole_feedback(n, lambda _: 0.)
    topics = [(Odometry,'/Odometry_to_base_link'), (LioInfo,'/point_lio_enhance/lio_info'),
              (PointCloud2,'/cloud_registered'), (JointState,'/sensors/g1/joint_states'),
              (Image,'/sensors/depth/image_raw'), (CameraInfo,'/sensors/depth/camera_info')]
    pubs = [n.create_publisher(t, name, qos_profile_sensor_data) for t,name in topics]
    clients = [n.create_client(t, '/spatial_memory/'+name)
               for t,name in [(GetRegion,'get_region'),(Locate,'locate'),(GetHistory,'get_history')]]
    diagnostic = []
    n.create_subscription(DiagnosticArray,'/spatial_memory/status',
                          lambda msg: diagnostic.extend({kv.key:kv.value for kv in st.values}
                                                       for st in msg.status),qos_profile_sensor_data)
    static_tf = StaticTransformBroadcaster(n)

    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=min(.01,max(0.0,end-time.monotonic())))

    def call(client, req):
        future = client.call_async(req)
        rclpy.spin_until_future_complete(n,future,timeout_sec=3.)
        assert future.done() and future.result() is not None, 'ROS service timeout'
        return future.result()

    def frame(points=((.6,.6,1.),), mm=None, joint=True, blank=False, bad_info=False):
        # Each pair is stamped independently at capture. A later LIO pair releases it to the adapter.
        ts = n.get_clock().now().to_msg()
        j = JointState()
        j.header.stamp = ts
        j.name = ['fixture_wrist' if joint else 'unrelated_joint']
        j.position = [0.0]
        pubs[3].publish(j)
        spin(.02)
        od = Odometry()
        od.header.frame_id = 'map'
        od.header.stamp = ts
        od.child_frame_id = 'g1_base_link'
        od.pose.pose.orientation.w = 1.
        info = LioInfo()
        info.header = od.header
        info.tracking_valid = True
        c = PointCloud2()
        c.header = od.header
        c.height, c.width = 1,len(points)
        c.fields = [PointField(name=k,offset=i*4,datatype=PointField.FLOAT32,count=1)
                    for i,k in enumerate('xyz')]
        c.point_step, c.row_step = 12,12*c.width
        c.data = array('B',b''.join(struct.pack('<fff',*v) for v in points))
        for pub,msg in zip(pubs[:3],(od,info,c)):
            pub.publish(msg)
        if mm is not None:
            image = Image()
            image.header.stamp = ts
            image.header.frame_id = 'fixture_optical'
            image.height, image.width, image.step = 7,33,66
            image.encoding = '16UC1'
            pixels = [mm]*(7*33)
            if blank:
                pixels[3*33+16]=0
            image.data = array('B',struct.pack('<'+'H'*len(pixels),*pixels))
            intr = CameraInfo()
            intr.header = image.header
            intr.width, intr.height = image.width,image.height
            intr.k = [100.,0.,16.,0.,100.,3.,0.,0.,1.]
            intr.d = [] if bad_info else [0.]*5
            intr.distortion_model = '' if bad_info else 'plumb_bob'
            pubs[4].publish(image)
            pubs[5].publish(intr)
        spin(.098)
        return ts.sec*10**9+ts.nanosec

    def locate(session,pid):
        req = Locate.Request()
        req.session, req.id, req.frame = session,pid,'map'
        return call(clients[1], req)

    node = None
    result = {'ros_domain':domain,'qualified_geometry':'synthetic ground truth, metres','passed':False}
    with tempfile.TemporaryDirectory() as tmp:
        params = Path(tmp)/'fixture.yaml'
        params.write_text(PARAMS)
        exe = Path(get_package_prefix('g1_spatial_memory'))/'lib/g1_spatial_memory/spatial_memory_node'
        try:
            spin(.65)
            assert not clients[0].service_is_ready(), 'existing spatial_memory service in test domain'
            assert all(n.count_publishers(name)==1 for _,name in topics), 'input topics not isolated'
            node = subprocess.Popen([str(exe),'--ros-args','--params-file',str(params)])
            for client in clients:
                assert client.wait_for_service(timeout_sec=10.), 'fixture node startup failed'
            end=time.monotonic()+8
            while not all(p.get_subscription_count() for p in pubs) and time.monotonic()<end:
                spin(.05)
            assert all(p.get_subscription_count() for p in pubs), 'missing sensor subscription'
            transforms=[]
            for child,x,z in [('fixture_optical',0.,0.),('fixture_hand',.05,.5)]:
                tf = TransformStamped()
                tf.header.stamp = n.get_clock().now().to_msg()
                tf.header.frame_id = 'map'
                tf.child_frame_id = child
                tf.transform.rotation.w = 1.
                tf.transform.translation.x, tf.transform.translation.z = x,z
                transforms.append(tf)
            static_tf.sendTransform(transforms)
            spin(.25)
            first = frame(points=((0.,0.,1.),(.1,0.,1.),(.05,0.,.5)))
            box = GetRegion.Request()
            box.frame = 'map'
            box.half_extent.x = box.half_extent.y = box.half_extent.z = 1.5
            box.limit=10
            region=call(clients[0],box)
            assert region.status=='ok' and len(region.points)==2, (region.status,len(region.points))
            free, behind_hand=sorted(region.points,key=lambda p:p.position.x)
            session=region.session
            assert abs(free.position.x)<1e-7 and abs(behind_hand.position.x-.1)<1e-6
            assert free.first_ns==first and behind_hand.first_ns==first
            result['inserted_points_after_self_filter']=len(region.points)
            # Direct depth association refreshes the first target. The other target lies behind the hand.
            positive = frame(mm=1000)
            frame()
            hit=locate(session,free.id)
            assert hit.status=='ok' and hit.point.last_direct_ns==positive, (hit.status,hit.point)
            # Three images with unusable calibration, a missing centre pixel, then stale joints.
            # None can advance the old position's clearance count.
            for _ in range(3):
                frame(mm=2000,bad_info=True)
            for _ in range(3):
                frame(mm=2000,blank=True)
            for _ in range(4):
                frame(mm=2000,joint=False)
            frame()
            prior=locate(session,free.id)
            assert prior.status=='ok' and prior.point.last_direct_ns==positive
            occl=frame(mm=500)
            frame()
            front=locate(session,free.id)
            hand=locate(session,behind_hand.id)
            assert all(v.status=='ok' and v.point.visibility=='occluded' for v in (front,hand)), (front,hand)
            assert front.point.evidence_ns==occl and hand.point.evidence_ns==occl
            assert front.point.last_direct_ns==positive and hand.point.last_direct_ns==first
            result['retained_before_passes']={'scene_shadow_ns':front.point.evidence_ns,'body_shadow_ns':hand.point.evidence_ns}
            passes=[frame(mm=2000)]
            passes.append(frame(mm=2000))
            # Release the 2nd pass without introducing another one.
            frame()
            second=locate(session,free.id)
            assert second.status=='ok' and second.point.visibility=='contradicted', (second.status,second.point)
            passes.append(frame(mm=2000))
            frame()
            gone=locate(session,free.id)
            protected=locate(session,behind_hand.id)
            assert gone.status=='cleared',gone.status
            assert protected.status=='ok' and protected.point.visibility=='occluded'
            h=GetHistory.Request()
            h.session,h.id,h.limit=session,free.id,4
            history=call(clients[2],h)
            assert history.status=='ok' and not history.point_available and len(history.events)==1
            assert history.events[0].reason=='cleared' and history.events[0].stamp_ns==passes[-1]
            h.id=behind_hand.id
            kept=call(clients[2],h)
            assert kept.point_available and not kept.events and kept.last_direct_ns==first
            result.update(independent_pass_ns=passes,terminal_event=history.events[0].reason,
                          body_protected_visibility=protected.point.visibility,
                          protected_last_direct_ns=protected.point.last_direct_ns)
            spin(1.1)
            assert diagnostic,'missing depth diagnostics'
            d=diagnostic[-1]
            for name in ('depth_hits','depth_occluded','depth_passes','depth_unknown','self_points_rejected',
                         'self_unavailable_frames','depth_rejected'):
                assert int(d[name])>0,(name,d)
            result.update(diagnostic=d,passed=True)
        finally:
            if node is not None and node.poll() is None:
                node.send_signal(signal.SIGINT)
                try:
                    node.wait(6)
                except subprocess.TimeoutExpired:
                    node.terminate()
                    node.wait(4)
            args.output.write_text(json.dumps(result,indent=2)+'\n')
            n.destroy_node()
            rclpy.shutdown()
    print(json.dumps(result))


if __name__=='__main__':
    main()
