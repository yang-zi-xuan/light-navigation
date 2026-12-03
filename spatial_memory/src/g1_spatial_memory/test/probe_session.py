"""Exercise the installed Foxy node with synthetic inputs in a private, loopback-only domain."""
import argparse
from array import array
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time
import traceback

import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from g1_spatial_memory.msg import MemoryPose
from g1_spatial_memory.srv import GetHistory, GetRegion, GetScene, Locate
from point_lio_enhance.msg import LioInfo


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def set_stamp(message, t, frame='map'):
    message.header.frame_id = frame
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(t, 10**9)


def yaw(q, angle):
    q.z = math.sin(angle / 2)
    q.w = math.cos(angle / 2)


def fixture_sole_feedback(node, sole_at):
    """Supply only an explicitly selected test floor. Run only on the isolated DDS fixtures."""
    qos = qos_profile_sensor_data
    pub = node.create_publisher(String, '/spatial_memory/body', qos)
    segments = [dict(a=[0.,1.,0.], b=[0.,1.,.15], radius_m=.04, kind=kind)
                for kind in ('arm',)*12+('leg','leg','head','trunk','hand','hand')]

    def on_pose(msg):
        t = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        z = sole_at(t)
        if z is None:
            return
        data = dict(schema_version=1, status='ok', fresh=True, frame=msg.header.frame_id,
                    session=str(msg.session), pose_ns=str(t), joint_ns=str(t),
                    sole_z_m=float(z), segments=segments)
        pub.publish(String(data=json.dumps(data)))
    return node.create_subscription(MemoryPose, '/spatial_memory/pose', on_pose, qos)


class Probe:
    def __init__(self, node, sole_z=None):
        self.node = node
        self.sole_z = sole_z
        if sole_z is not None:
            self.sole_sub = fixture_sole_feedback(node, lambda _: self.sole_z)
        qos = qos_profile_sensor_data
        self.odom = node.create_publisher(Odometry, '/Odometry_to_base_link', qos)
        self.info = node.create_publisher(LioInfo, '/point_lio_enhance/lio_info', qos)
        self.cloud = node.create_publisher(PointCloud2, '/cloud_registered', qos)
        self.tf = TransformBroadcaster(node)
        self.poses = []
        self.diags = []
        self.pose_sub = node.create_subscription(MemoryPose, '/spatial_memory/pose', self.poses.append, qos)
        self.status_sub = node.create_subscription(DiagnosticArray, '/spatial_memory/status',
            lambda msg: self.diags.extend({v.key: v.value for v in s.values} for s in msg.status), qos)
        self.scene_cli = node.create_client(GetScene, '/spatial_memory/get_scene')
        self.region_cli = node.create_client(GetRegion, '/spatial_memory/get_region')
        self.locate_cli = node.create_client(Locate, '/spatial_memory/locate')
        self.history_cli = node.create_client(GetHistory, '/spatial_memory/get_history')

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=min(.02, max(0., end - time.monotonic())))

    def wait(self, predicate, message, timeout=5.):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return
            self.spin(.025)
        require(False, message)

    def call(self, client, request):
        future = client.call_async(request)
        self.wait(future.done, 'service timeout ' + client.srv_name)
        return future.result()

    def region(self):
        request = GetRegion.Request()
        request.frame = 'map'
        request.half_extent.x = request.half_extent.y = request.half_extent.z = 5.
        request.limit = 64
        return self.call(self.region_cli, request)

    def locate(self, ref, frame='map'):
        request = Locate.Request()
        request.session, request.id = ref
        request.frame = frame
        return self.call(self.locate_cli, request)

    def history(self, ref):
        request = GetHistory.Request()
        request.session, request.id = ref
        request.limit = 8
        return self.call(self.history_cli, request)

    def pair(self, t, x=.5, valid=True):
        od = Odometry()
        set_stamp(od, t)
        od.child_frame_id = 'g1_base_link'
        od.pose.pose.position.x, od.pose.pose.position.y = x, .3
        yaw(od.pose.pose.orientation, math.pi/2)
        info = LioInfo()
        set_stamp(info, t)
        info.tracking_valid = valid
        self.odom.publish(od)
        self.info.publish(info)

    def point(self, t, xyz, publisher=None):
        cloud = PointCloud2()
        set_stamp(cloud, t)
        cloud.height = cloud.width = 1
        cloud.fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                        for i, name in enumerate('xyz')]
        cloud.point_step = cloud.row_step = 12
        cloud.is_dense = True
        cloud.data = array('B', struct.pack('<fff', *xyz))
        (publisher if publisher is not None else self.cloud).publish(cloud)

    def hand(self, t, lateral):
        # map<-base is yaw +90 degrees. base<-hand is yaw -90, so hand axes match map.
        transform = TransformStamped()
        set_stamp(transform, t, 'g1_base_link')
        transform.child_frame_id = 'test_right_palm'
        tr = transform.transform
        tr.translation.x, tr.translation.y, tr.translation.z = .2, lateral, .2
        yaw(tr.rotation, -math.pi/2)
        self.tf.sendTransform(transform)


def verify_hand(p, ref, expected):
    p.wait(lambda: p.locate(ref, 'test_right_palm').status == 'ok', 'missing exact-stamp palm TF')
    reply = p.locate(ref, 'test_right_palm')
    v = reply.point.position
    residual = math.sqrt(sum((a-b)**2 for a, b in zip((v.x, v.y, v.z), expected)))
    require(residual < 1e-5, 'hand reprojection residual ' + str(residual))
    return residual


def run(p, result):
    p.wait(lambda: all(q.get_subscription_count() for q in (p.odom, p.info, p.cloud)),
           'missing geometry subscriptions')
    require(all(c.wait_for_service(timeout_sec=3.) for c in (p.region_cli, p.locate_cli, p.history_cli)),
            'missing geometry services')
    p.spin(.3)
    require(p.region().status == 'no_valid_pose', 'unexpected initial geometry or other publisher')
    t0 = p.node.get_clock().now().nanoseconds
    p.hand(t0, .1)
    p.pair(t0)
    p.point(t0, (1., 2., .6))
    p.wait(lambda: len(p.region().points) == 1, 'initial target not stored')
    initial = p.region()
    ref = initial.session, initial.points[0].id
    p.wait(lambda: any(row.session == initial.session for row in p.poses), 'missing qualified pose')
    residuals = [verify_hand(p, ref, (.6, 1.5, .4))]

    t1 = max(t0+100000000, p.node.get_clock().now().nanoseconds)
    p.pair(t1, x=.6)
    p.wait(lambda: p.region().pose_ns == t1, 'pose-only update not accepted')
    require(p.locate(ref, 'test_right_palm').status == 'frame_unavailable', 'old hand TF reused')
    p.hand(t1, .5)
    residuals.append(verify_hand(p, ref, (.9, 1.5, .4)))
    q = p.locate(ref, 'test_right_palm').point
    require(q.last_direct_ns == t0 and q.position_basis == 'historical_only',
            'pose-only movement changed last direct observation')
    result['hand_residual_m'] = residuals
    result['pose_only_retained_source_stamp'] = True

    t2 = max(t1+100000000, p.node.get_clock().now().nanoseconds)
    p.pair(t2, valid=False)
    p.point(t2, (-1., 1., .5))
    p.wait(lambda: not p.region().fresh, 'lost tracking did not invalidate query pose')
    p.spin(.08)
    bad = p.region()
    require(bad.pose_ns == t1 and len(bad.points) == 1, 'lost tracking inserted geometry')
    t3 = max(t2+100000000, p.node.get_clock().now().nanoseconds)
    p.pair(t3, x=.6)
    p.wait(lambda: p.region().pose_ns == t3, 'tracking did not recover')
    require(not p.region().fresh, 'pre-interruption cloud declared live after pose-only recovery')
    require(p.locate(ref).status == 'ok' and p.history(ref).last_direct_ns == t0, 'old point changed')
    result['tracking_recovered_in_same_session'] = True

    rogue = p.node.create_publisher(PointCloud2, '/cloud_registered', qos_profile_sensor_data)
    p.wait(lambda: rogue.get_subscription_count() > 0 and p.node.count_publishers('/cloud_registered') == 2,
           'second publisher discovery failed')
    p.spin(.3)
    t4 = p.node.get_clock().now().nanoseconds
    p.pair(t4, x=.6)
    p.point(t4, (1.4, .4, .5))
    p.point(t4, (-1.4, .5, .7), rogue)
    p.wait(lambda: p.region().pose_ns == t4, 'valid independent pose rejected during cloud ambiguity')
    p.spin(.1)
    both = p.region()
    require(both.session == initial.session and len(both.points) == 1, 'ambiguous cloud merged')
    p.wait(lambda: any(int(row['bad_input']) >= 2 for row in p.diags), 'missing dual-source rejection counters')
    result['overlapping_cloud_publishers_rejected'] = True

    p.node.destroy_publisher(p.cloud)
    p.wait(lambda: p.node.count_publishers('/cloud_registered') == 1, 'old cloud owner still discovered')
    p.spin(.3)
    t5 = p.node.get_clock().now().nanoseconds
    p.point(t5, (.4, .3, .5), rogue)
    # The new source triggers a reset before the next matching pair is submitted.
    p.wait(lambda: p.region().session != initial.session, 'new cloud endpoint did not change session')
    p.pair(t5, x=.6)
    p.wait(lambda: len(p.region().points) == 1, 'new cloud owner did not become usable')
    second = p.region()
    ref2 = second.session, second.points[0].id
    require(p.locate(ref).status == 'session_mismatch' and p.history(ref).status == 'session_mismatch',
            'old ID resolved after new owner allocated a point')
    result['publisher_change_invalidated_locate_and_history'] = True

    old = t5 - 6*10**9
    p.pair(old, x=.6)
    p.spin(.08)
    require(p.region().session == second.session and p.region().pose_ns == t5, 'single old sample reset map')
    p.pair(old+100000000, x=.6)
    p.wait(lambda: p.region().session != second.session, 'confirmed backward clock did not change session')
    p.point(old+100000000, (.4, .3, .5), rogue)
    p.wait(lambda: len(p.region().points) == 1, 'no geometry in new time epoch')
    third = p.region()
    require(not third.fresh and p.locate(ref2).status == 'session_mismatch', 'previous epoch leaked')
    result['clock_rollback_sessions'] = [str(s) for s in (initial.session, second.session, third.session)]
    result['distinct_sessions'] = len(set(result['clock_rollback_sessions']))
    require(result['distinct_sessions'] == 3, 'repeated epoch identity')
    # An advancing localization source without matching feet must keep publishing
    # physical poses, retain prior geometry and mark the map stale. A later valid
    # sole resumes admission at the new gravity height in the same session.
    p.sole_z = None
    missing_t = p.node.get_clock().now().nanoseconds
    p.pair(missing_t, x=.6)
    p.point(missing_t, (.6,.4,.8), rogue)
    scene = lambda: p.call(p.scene_cli, GetScene.Request())
    p.wait(lambda: scene().pose_ns == missing_t and scene().status == 'waiting_for_measured_sole',
           'missing feet either blocked pose publication or left cloud current')
    # Await expiry of this unanswered source stamp even if a previous startup already missed FK.
    p.spin(.30)
    p.wait(lambda: any(int(row.get("missing_sole_frames",0))>0 for row in p.diags),
           "timed out waiting for unanswered FK window to expire")
    absent = scene()
    require(not absent.fresh and not absent.sole_available and absent.cloud_ns < missing_t and
            len(p.region().points)==1 and not p.region().fresh, 'unqualified geometry survived freshness gate')
    p.sole_z = .3
    for z in (.2, 2.11, .7):
        p.spin(.10)
        t = p.node.get_clock().now().nanoseconds
        p.pair(t,x=.6)
        p.point(t,(.6,.4,z),rogue)
        p.wait(lambda: scene().cloud_ns == t,'foot-gated admission did not recover')
    recovered=scene()
    actual=dict(session=str(recovered.session), expected_session=str(third.session), fresh=recovered.fresh,
                status=recovered.status, sole_available=recovered.sole_available, sole_z_m=recovered.sole_z_m,
                sole_pose_ns=recovered.sole_pose_ns, pose_ns=recovered.pose_ns, limit=recovered.point_pool_limit,
                radius=recovered.horizontal_radius_m, height=recovered.height_m,
                zs=sorted(round(v.position.z,2) for v in p.region().points))
    result['recovered_cylinder']=actual
    require(recovered.session==third.session and recovered.fresh and recovered.sole_available and
            abs(recovered.sole_z_m-.3)<1e-8 and recovered.sole_pose_ns==recovered.pose_ns and
            recovered.point_pool_limit==4096 and recovered.horizontal_radius_m==4. and recovered.height_m==1.8 and
            sorted(round(v.position.z,2) for v in p.region().points)==[.5,.7],
            'sole-aligned interval, current limits, recovery or historical retention incorrect: '+str(actual))
    result['measured_sole_loss_and_recovery']=True
    result['passed'] = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('output', type=Path)
    args = ap.parse_args()
    require(os.getenv('ROS_DOMAIN_ID') == '177' and os.getenv('ROS_LOCALHOST_ONLY') == '1' and
            os.getenv('RMW_IMPLEMENTATION') == 'rmw_fastrtps_cpp', 'requires localhost-only Fast RTPS domain 177')
    rclpy.init()
    n = rclpy.create_node('spatial_session_fixture')
    proc = None
    result = dict(passed=False, ros_domain=177, rmw='rmw_fastrtps_cpp', fixture='synthetic_localhost')
    try:
        probe = Probe(n, sole_z=0.)
        probe.spin(.5)
        require(all(n.count_publishers(name) == 1 for name in
                    ('/cloud_registered', '/Odometry_to_base_link', '/point_lio_enhance/lio_info')),
                'input topics already in use')
        require(not probe.region_cli.service_is_ready(), 'geometry service already running')
        exe = Path(get_package_prefix('g1_spatial_memory'))/'lib/g1_spatial_memory/spatial_memory_node'
        proc = subprocess.Popen([str(exe), '--ros-args', '-p', 'capacity:=4096', '-p', 'fresh_s:=2.0'])
        run(probe, result)
    except Exception:
        result['failure'] = traceback.format_exc()
        raise
    finally:
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=8)
        n.destroy_node()
        rclpy.shutdown()
        args.output.write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result))


if __name__ == '__main__':
    main()
