#!/usr/bin/env python3
"""Publish lightweight joint geometry in pelvis or map coordinates; no command outputs."""
from collections import deque
import json
import math
import os
import time

from body_kinematics import G1Model, transform
from dfq_feedback import FEEDBACK_HOLD_NS, FingerModel, HandFeedback, HandObserver
from joint_feedback_input import JointInput, NativeJointReader, input_topics


def xyz(v):
    return (v.x,v.y,v.z)


def quat(q):
    return (q.x,q.y,q.z,q.w)


class BodyState:
    """Keep timestamp domains explicit: lowstate has a device tick and a host receipt time."""
    def __init__(self, model, joint_age_ns, pose_age_ns, pair_slop_ns, pose_history_ns=None, hold_ns=FEEDBACK_HOLD_NS):
        self.model=model
        self.hold_ns=hold_ns
        self.session=None
        self.epoch=time.monotonic_ns()
        self.joint_age=joint_age_ns
        self.pose_age=pose_age_ns
        self.slop=pair_slop_ns
        # A registered scan may arrive after the latest live-joint deadline.
        # Its FK must use the joints measured at the scan stamp, in the same clock epoch.
        self.pose_history=pose_age_ns if pose_history_ns is None else pose_history_ns
        self.samples=deque(maxlen=512)
        self.pose=None
        self.issue='waiting_for_joints'

    def reset(self, issue):
        self.samples.clear()
        self.pose=None
        self.epoch+=1
        self.issue=issue

    def joints(self, stamp, received, tick, mode, machine, angles):
        if mode!=0 or len(angles)!=29 or not all(math.isfinite(v) for v in angles):
            self.reset('unsupported_joint_mode' if mode!=0 else 'invalid_joints')
            return
        if self.samples:
            prev=self.samples[-1]
            if stamp<prev[0] or received<prev[1] or machine!=prev[4] or (tick-prev[2])%2**32>2**31:
                self.reset('waiting_for_joints')
            elif tick==prev[2]:
                return
        self.samples.append((stamp,received,tick,angles,machine))
        self.issue=None

    def accept_pose(self, stamp, received, session, matrix):
        if stamp<=0 or not session:
            self.pose=None
            return False
        if self.session is None:
            # Before the first map there is no session evidence for long-held
            # joints. Preserve only the active scan-pairing window at startup.
            self.samples = deque((s for s in self.samples if
                                  0 <= received-s[1] <= self.pose_history and
                                  abs(stamp-s[0]) <= self.pose_history), maxlen=self.samples.maxlen)
            self.epoch += 1  # The hand observer must also leave the unbound epoch.
            if not self.samples and self.issue is None:
                self.issue='waiting_for_joints'
        elif self.session!=session:
            self.reset('waiting_for_joints')
        self.session=session
        if self.pose and stamp<=self.pose[0]:
            return False
        self.pose=(stamp,received,session,matrix)
        return True

    def snapshot(self, now, steady, mount, ambiguous_source=False):
        row=dict(schema_version=1,feedback_epoch=str(self.epoch),status=self.issue,frame='pelvis',fresh=False,
                 session=None,pose_ns=None,joint_ns=None,joint_offset_ms=None,joint_tick=None,
                 links=[],segments=[],sensors=[],joints_rad={},
                 sources=dict(urdf=self.model.source,urdf_sha256=self.model.checksum,
                              joint_time='host_ros_receipt',geometry='urdf_fk_display_capsules',
                              mount='urdf_mid360_link',map_anchor='unavailable',
                              finger_state='unobserved'))
        if ambiguous_source:
            self.reset('multiple_joint_sources')
            row.update(status=self.issue,feedback_epoch=str(self.epoch))
            return row
        if not self.samples:
            return row
        latest=self.samples[-1]
        def age(sample):
            return max(steady-sample[1], now-sample[0])
        if steady<latest[1] or now<latest[0]:
            self.reset('joint_clock_reset')
            row.update(status=self.issue,feedback_epoch=str(self.epoch))
            return row
        if age(latest)>self.hold_ns:
            row['status']='stale_joints'
            return row
        held=age(latest)>self.joint_age
        sample=latest
        reference=None
        row.update(status='pose_unavailable',fresh=True)
        if self.pose:
            t,receipt,session,matrix=self.pose
            if not (0<=steady-receipt<=self.pose_age and -50000000<=now-t<=self.pose_history):
                row['status']='stale_pose'
            elif mount is None:
                row['status']='mount_tf_unavailable'
            else:
                matched=min(self.samples,key=lambda s:abs(s[0]-t))
                aligned=abs(matched[0]-t)<=self.slop and 0<=steady-matched[1]<=self.pose_history
                # A missed pair can use the last actual angles before this pose. Re-anchor
                # those angles at the accepted LIO pose so the model follows the robot.
                if not aligned:
                    matched=next((s for s in reversed(self.samples) if s[0]<=t), None)
                if matched is None or age(matched)>self.hold_ns:
                    row['status']='joint_pose_unaligned'
                else:
                    sample=matched
                    held=held or not aligned
                    reference=matrix @ mount
                    row.update(status='ok',frame='map',session=str(session),pose_ns=str(t),
                               pose_source_age_ms=round((now-t)/1e6,3),
                               joint_offset_ms=round((sample[0]-t)/1e6,3))
                    row['sources']['map_anchor']='accepted_lio_pose_and_lidar_tf'
        if held:
            row.update(status='held_joints',fresh=False)
        row.update(joint_ns=str(sample[0]),joint_tick=sample[2],
                   joint_age_ms=round(age(sample)/1e6,3),mode_pr=0,mode_machine=sample[4],
                   **self.model.geometry(sample[3],reference))
        if held:
            row['sole_z_m'] = None
        return row


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener, TransformException
    from unitree_hg.msg import LowState
    from g1_spatial_memory.msg import MemoryPose
    from ament_index_python.packages import get_package_share_directory
    class Publisher(Node):
        def __init__(self):
            super().__init__('g1_spatial_body')
            default_model=os.path.join(get_package_share_directory('g1_spatial_memory'),'config','g1_body_29dof.json')
            model=G1Model(self.declare_parameter('model_file',default_model).value)
            self.base=self.declare_parameter('base_frame','g1_base_link').value
            self.lidar=self.declare_parameter('lidar_frame','livox_frame').value
            hz=self.declare_parameter('body_hz',10.0).value
            if not (0<hz<=30):
                raise ValueError('body_hz must be in (0,30]')
            qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
            self.state=BodyState(model,350000000,350000000,100000000,pose_history_ns=650000000)
            default_fingers=os.path.join(os.path.dirname(default_model),'g1_dfq_fingers.json')
            self.fingers=FingerModel(self.declare_parameter('finger_model_file',default_fingers).value,model.checksum)
            self.hands=HandFeedback()
            self.hand_epoch=self.state.epoch
            ports={side:self.declare_parameter('dfq_'+side+'_port',os.getenv('G1_DFQ_'+side.upper()+'_PORT','')).value
                   for side in ('left','right')}
            if ports['left'] and ports['right'] and os.path.realpath(ports['left'])==os.path.realpath(ports['right']):
                raise ValueError('left and right DFQ hands must use separate ports')
            self.observer=HandObserver(self.hands,
                self.declare_parameter('dfq_driver_dir',os.getenv('G1_DFQ_DRIVER_DIR','')).value,ports,
                self.declare_parameter('dfq_state_dir','~/.local/state/astra-navigation/inspire-dfq').value,
                self.declare_parameter('dfq_read_idle_serial',os.getenv('G1_DFQ_READ_IDLE_SERIAL')=='1').value,
                lambda:self.get_clock().now().nanoseconds)
            self.tf=Buffer()
            self.listener=TransformListener(self.tf,self)
            self.out=self.create_publisher(String,'/spatial_memory/body',1)
            requested=input_topics(self.declare_parameter('joint_topic','auto').value)
            topics=[]
            for name in requested:
                # Foxy exposes a resolved/remapped topic name on the subscription handle.
                # Resolve before opening the native reader; these handles are never spun.
                temporary=self.create_subscription(LowState,name,lambda _:None,qos,raw=True)
                resolved=temporary.topic_name
                self.destroy_subscription(temporary)
                if resolved not in topics:
                    topics.append(resolved)
            self.joint_input=JointInput(self.state)
            from ament_index_python.packages import get_package_prefix
            library=os.path.join(get_package_prefix('g1_spatial_memory'),'lib','g1_spatial_memory',
                                 'libg1_joint_reader.so')
            self.joint_reader=NativeJointReader(topics,self.state.joint_age,library)
            # Keep at most 100 actual samples/s in the 512-entry pose-pairing history.
            # The native subscriber timestamps and deduplicates each actual writer before this poll.
            self.create_timer(.01,self.read_joints)
            self.create_subscription(MemoryPose,'/spatial_memory/pose',self.on_pose,qos)
            self.create_timer(1./hz,self.publish_body)

        def read_joints(self):
            self.joint_input.update(self.joint_reader.read())

        def on_pose(self,msg):
            if msg.header.frame_id!='map':
                self.state.pose=None
                return
            try:
                matrix=transform(xyz(msg.pose.position),quat(msg.pose.orientation))
            except ValueError:
                self.state.pose=None
                return
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if self.state.accept_pose(stamp,time.monotonic_ns(),msg.session,matrix):
                # LIO health pairing already adds latency. Publish the matched FK sample
                # now so a periodic heartbeat cannot consume its remaining freshness window.
                self.publish_body()

        def publish_body(self):
            mount=None
            if self.state.pose:
                try:
                    stamp=Time(nanoseconds=self.state.pose[0])
                    t=self.tf.lookup_transform(self.base,self.lidar,stamp).transform
                    mount=transform(xyz(t.translation),quat(t.rotation))
                except (ValueError,TransformException):
                    pass
            row=self.state.snapshot(self.get_clock().now().nanoseconds,time.monotonic_ns(),mount)
            if self.hand_epoch!=self.state.epoch:
                self.hands.reset(time.monotonic_ns())
                self.hand_epoch=self.state.epoch
            self.hands.attach(row,self.fingers,self.get_clock().now().nanoseconds,time.monotonic_ns())
            row['sources'].update(self.joint_input.provenance(),base_frame=self.base,lidar_frame=self.lidar)
            self.out.publish(String(data=json.dumps(row,separators=(',',':'),allow_nan=False)))
    rclpy.init()
    node=Publisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.joint_reader.close()
        node.observer.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
