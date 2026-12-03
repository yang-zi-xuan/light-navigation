"""Observe existing body poses, real hand registers and comparison FK. Emits JSON only."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

root = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts'))
from body_kinematics import transform
from dfq_feedback import FingerModel, HandFeedback, HandObserver, SIDES

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float,default=6.)
    args=parser.parse_args()
    driver_dir=os.environ['G1_DFQ_DRIVER_DIR']
    sys.path.insert(0,driver_dir)
    from agent_harness.inspire_dfq_index_plan import _Geometry
    comparator={s:_Geometry(s) for s in SIDES}
    model_cfg=root/'config/g1_dfq_fingers.json'
    model=FingerModel(model_cfg,json.loads(model_cfg.read_text())['source_sha256'])
    rclpy.init()
    node=rclpy.create_node('spatial_dfq_readonly_probe')
    reads={s:[] for s in SIDES}
    class Trace(HandFeedback):
        def observe(self,side,source,data,begin_ns,end_ns,received):
            super().observe(side,source,data,begin_ns,end_ns,received)
            reads[side].append(dict(source=source,begin_ns=str(begin_ns),read_ms=round((end_ns-begin_ns)/1e6,2),
                                    status=self.status[side],positions_raw=data.get('positions')))
    feedback=Trace()
    observer=HandObserver(feedback,driver_dir,{s:os.environ['G1_DFQ_'+s.upper()+'_PORT'] for s in SIDES},
                          '~/.local/state/astra-navigation/inspire-dfq',True,lambda:node.get_clock().now().nanoseconds)
    statuses={s:Counter() for s in SIDES}
    samples={s:{} for s in SIDES}
    translation,orientation={s:0. for s in SIDES},{s:0. for s in SIDES}
    frames=0
    body_states=Counter()
    def body_sample(msg):
        nonlocal frames
        body=json.loads(msg.data)
        body_states[body['status']]+=1
        if body['frame']!='map' or not body.get('fresh'):
            return
        frames+=1
        body['links']=[v for v in body['links'] if not v.get('hand_side')]
        feedback.attach(body,model,node.get_clock().now().nanoseconds,time.monotonic_ns())
        by_name={v['name']:v for v in body['links']}
        for side,prefix in zip(SIDES,('L_','R_')):
            row=body['hands'][side]
            statuses[side][row['status']]+=1
            if not row['geometry_available']:
                continue
            samples[side][row['sample_ns']]=[row['positions_raw'],row['age_ms'],row['pose_offset_ms'],row['read_span_ms']]
            rot,offset=comparator[side].link_poses(np.asarray([row['positions_raw']]))
            palm=by_name[prefix+'hand_base_link']
            base=transform(palm['xyz'],palm['quat_xyzw'])
            for i,(joint,_) in enumerate(model.rows[side],start=1):
                link=by_name[joint['child']]
                T=transform(link['xyz'],link['quat_xyzw'])
                translation[side]=max(translation[side],float(np.linalg.norm(T[:3,3]-(base[:3,:3]@offset[i][0]+base[:3,3]))))
                orientation[side]=max(orientation[side],float(abs(T[:3,:3]-base[:3,:3]@rot[i][0]).max()))
    node.create_subscription(String,'/spatial_memory/body',body_sample,qos_profile_sensor_data)
    start=time.monotonic()
    try:
        while time.monotonic()-start<args.seconds:
            rclpy.spin_once(node,timeout_sec=.1)
    finally:
        observer.close()
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(dict(ros_body_frames=frames,body_status=body_states,serial_reads=reads,
                          seconds=time.monotonic()-start,status=statuses,
                          samples=samples,max_link_xyz_error_m=translation,max_rotation_element_error=orientation)))

if __name__=='__main__':
    main()
