#!/usr/bin/env python3
"""Publish read-only G1 joint and hand geometry in pelvis coordinates."""
import json
import math
import os
import time

from body_kinematics import G1Model
from dfq_feedback import FEEDBACK_HOLD_NS, FingerModel, HandFeedback, HandObserver
from joint_feedback_input import JointInput, NativeJointReader, input_topics


class BodyState:
    """Keep device ticks and host receipt times separate."""

    def __init__(self, model, joint_age_ns, hold_ns=FEEDBACK_HOLD_NS):
        self.model = model
        self.hold_ns = hold_ns
        self.epoch = time.monotonic_ns()
        self.joint_age = joint_age_ns
        self.latest = None
        self.issue = 'waiting_for_joints'

    def reset(self, issue):
        self.latest = None
        self.epoch += 1
        self.issue = issue

    def joints(self, stamp, received, tick, mode, machine, angles):
        if mode != 0 or len(angles) != 29 or not all(math.isfinite(value) for value in angles):
            self.reset('unsupported_joint_mode' if mode != 0 else 'invalid_joints')
            return
        if self.latest is not None:
            previous_stamp, previous_receipt, previous_tick, _, previous_machine = self.latest
            if (stamp < previous_stamp or received < previous_receipt or machine != previous_machine
                    or (tick - previous_tick) % 2**32 > 2**31):
                self.reset('waiting_for_joints')
            elif tick == previous_tick:
                return
        self.latest = (stamp, received, tick, angles, machine)
        self.issue = None

    def snapshot(self, now, steady):
        row = dict(schema_version=1, feedback_epoch=str(self.epoch), status=self.issue, frame='pelvis',
                   fresh=False, joint_ns=None, joint_tick=None, links=[], segments=[], sensors=[], joints_rad={},
                   sources=dict(urdf=self.model.source, urdf_sha256=self.model.checksum,
                                joint_time='host_ros_receipt', geometry='urdf_fk_display_capsules',
                                finger_state='unobserved'))
        if self.latest is None:
            return row
        stamp, received, tick, angles, machine = self.latest
        if steady < received or now < stamp:
            self.reset('joint_clock_reset')
            return dict(row, status=self.issue, feedback_epoch=str(self.epoch))
        age_ns = max(steady - received, now - stamp)
        if age_ns > self.hold_ns:
            return dict(row, status='stale_joints')
        fresh = age_ns <= self.joint_age
        return dict(row, status='ok' if fresh else 'held_joints', fresh=fresh, joint_ns=str(stamp),
                    joint_tick=tick, joint_age_ms=round(age_ns / 1e6, 3), mode_pr=0,
                    mode_machine=machine, **self.model.geometry(angles))


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    from unitree_hg.msg import LowState
    from ament_index_python.packages import get_package_share_directory
    class Publisher(Node):
        def __init__(self):
            super().__init__('g1_spatial_body')
            default_model=os.path.join(get_package_share_directory('g1_spatial_memory'),'config','g1_body_29dof.json')
            model=G1Model(self.declare_parameter('model_file',default_model).value)
            hz=self.declare_parameter('body_hz',10.0).value
            if not (0<hz<=30):
                raise ValueError('body_hz must be in (0,30]')
            qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
            self.state=BodyState(model, 350_000_000)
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
            # The native subscriber timestamps and deduplicates each actual writer before this poll.
            self.create_timer(.01,self.read_joints)
            self.create_timer(1./hz,self.publish_body)

        def read_joints(self):
            self.joint_input.update(self.joint_reader.read())

        def publish_body(self):
            now = self.get_clock().now().nanoseconds
            steady = time.monotonic_ns()
            row = self.state.snapshot(now, steady)
            if self.hand_epoch!=self.state.epoch:
                self.hands.reset(steady)
                self.hand_epoch=self.state.epoch
            self.hands.attach(row, self.fingers, now, steady)
            row['sources'].update(self.joint_input.provenance())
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
