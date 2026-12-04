"""Cross-check live body messages against independent TF and lowstate subscribers.

Run in the sensor domain with the spatial package and unitree_hg overlays sourced.
The probe subscribes to sensor and state topics and performs only local TF queries.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from unitree_hg.msg import LowState

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from body_kinematics import G1Model,transform
from g1_body_model import quat,xyz
from joint_feedback_input import input_topics


def distribution(values):
    if not values:
        return None
    return dict(zip(('min','median','p95','max'),map(float,np.percentile(values,[0,50,95,100]))))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    parser.add_argument('--seconds',type=float,default=6)
    parser.add_argument('--joint-topic',default='auto',help='Match the body node joint_topic parameter')
    args=parser.parse_args()
    model=G1Model(Path(__file__).resolve().parents[1]/'config/g1_body_29dof.json')
    rclpy.init()
    node=rclpy.create_node('g1_body_cross_check')
    tf=Buffer()
    listener=TransformListener(tf,node)
    joints,rows={},[]
    def record(topic):
        def receive(msg):
            key=(topic,msg.tick)
            angles=[motor.q for motor in msg.motor_state[:29]]
            if key not in joints:
                joints[key]=angles
            elif joints[key]!=angles:
                joints[key]=None
        return receive
    for topic in input_topics(args.joint_topic):
        # Label samples with the effective topic, including namespaces or remappings.
        sub=node.create_subscription(LowState,topic,record(topic),qos_profile_sensor_data)
        sub.callback=record(sub.topic_name)
    node.create_subscription(String,'/spatial_memory/body',
                             lambda m:rows.append((time.monotonic(),json.loads(m.data),len(m.data))),qos_profile_sensor_data)
    started=time.monotonic()
    while time.monotonic()-started<args.seconds:
        rclpy.spin_once(node,timeout_sec=.05)
    tick_errors,position_errors,angular_errors=[],[],[]
    statuses=Counter(row['status'] for _,row,_ in rows)
    aligned=[(t,row,size) for t,row,size in rows if row['status']=='ok' and row['fresh'] and row['frame']=='map']
    last_details={}
    for _,row,_ in aligned:
        tick=row['joint_tick']
        measured=joints.get((row['sources']['joint_topic'],tick))
        if measured is not None:
            q=[row['joints_rad'][name] for name in model.names]
            tick_errors.append(float(np.max(np.abs(np.array(q)-measured))))
        source=row['sources']
        try:
            ref=tf.lookup_transform('map',source['lidar_frame'],Time(nanoseconds=int(row['pose_ns']))).transform
        except TransformException:
            continue
        lidar=next(s for s in row['sensors'] if s['link']=='mid360_link')
        matrix=transform(lidar['xyz'],lidar['quat_xyzw'])
        direct=transform(xyz(ref.translation),quat(ref.rotation))
        position_errors.append(np.linalg.norm(matrix[:3,3]-direct[:3,3]))
        rotation=direct[:3,:3].T@matrix[:3,:3]
        angular_errors.append(np.arccos(np.clip((np.trace(rotation)-1)/2,-1,1)))
        last_details=dict(links=len(row['links']),angles=len(row['joints_rad']),segments=len(row['segments']),
                          sensors=[s['name'] for s in row['sensors']],source=source,session=row['session'])
    node.destroy_node()
    rclpy.shutdown()
    result=dict(measured_seconds=args.seconds,statuses=dict(statuses),total_messages=len(rows),
                map_aligned_messages=len(aligned),distinct_joint_ticks=len(set(r['joint_tick'] for _,r,_ in aligned)),
                message_interval_ms=distribution([1000*(b[0]-a[0]) for a,b in zip(rows,rows[1:])]),
                payload_bytes=distribution([n for _,_,n in rows]),
                joint_offset_abs_ms=distribution([abs(row['joint_offset_ms']) for _,row,_ in aligned]),
                compared_tick_pairs=len(tick_errors),max_angle_error_rad=distribution(tick_errors),
                compared_tf_pairs=len(position_errors),lidar_position_error_m=distribution(position_errors),
                lidar_rotation_error_rad=distribution(angular_errors),last=last_details,
                scope='agreement of published model and LIO TF/actual joint feedback; external calibration accuracy unmeasured')
    result['passed']=bool(len(aligned)>=5 and len(tick_errors)>=3 and len(position_errors)>=3
                          and max(tick_errors)<1e-6 and max(position_errors)<1e-5 and max(angular_errors)<1e-5)
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps(result))
    return 0 if result['passed'] else 1


if __name__=='__main__':
    sys.exit(main())
