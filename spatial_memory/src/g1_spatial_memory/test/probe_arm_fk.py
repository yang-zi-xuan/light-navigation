"""Replay a read-only G1-15 lowstate snapshot through robot_state_publisher in a local test domain.

Run on a host with Foxy, NumPy, tf2_ros and robot_state_publisher:
  ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=173 python3 probe_arm_fk.py model.urdf snapshot.json result.json

Only private replay JointState/TF topics are used. The replay stamp is assigned here.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import uuid
from xml.etree import ElementTree as ET

import numpy as np


URDF_SHA256 = "e2b2d6bfe58f6b8d57b9f28df9ad9e5e5d0ea728f562e925b8b1482a902b6ff3"
ROOT = "torso_link"
SIDES = ("left", "right")
# G1JointIndex in the official example/g1/low_level/g1_ankle_swing_example.cpp, slots 15..28.
ARM = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")
NAMES = [side+"_"+part+"_joint" for side in SIDES for part in ARM]
TRANSLATION_TOLERANCE_M = 1e-6
ROTATION_TOLERANCE_RAD = 1e-6


def capture(raw):
    doc = json.loads(raw)
    body = doc["body"]
    if doc.get("read_only") is not True or type(body["count"]) is not int or body["count"] < 1:
        raise ValueError("expected a populated read-only read_hardware snapshot")
    if not math.isfinite(body["age_ms"]) or body["age_ms"] < 0 or type(body["tick"]) is not int:
        raise ValueError("invalid lowstate capture metadata")
    q = body["joints_q_rad"]
    if not isinstance(q,list) or len(q)<29 or not all(
            type(v) in (int,float) and math.isfinite(v) for v in q[15:29]):
        raise ValueError("expected finite measured motor positions at slots 15..28")
    return body, {name:float(q[i]) for i,name in enumerate(NAMES,15)}


def vector(joint, field, attribute, default):
    item = joint.find(field)
    value = default if item is None else item.get(attribute,default)
    result = np.asarray([float(v) for v in value.split()])
    if result.shape!=(3,) or not np.isfinite(result).all():
        raise ValueError("invalid %s of %s" % (field,joint.get("name")))
    return result


def rotation(axis, angle):
    axis = np.asarray(axis,dtype=float)
    norm = np.linalg.norm(axis)
    if norm <= 0:
        raise ValueError("zero joint axis")
    x,y,z = axis/norm
    k = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3) + math.sin(angle)*k + (1-math.cos(angle))*(k@k)


def fk(raw, angles):
    """URDF joint origin is parent-fixed XYZ/RPY, followed by local axis rotation."""
    robot = ET.fromstring(raw)
    by_child = {}
    for joint in robot.findall("joint"):
        child = joint.find("child").attrib["link"]
        if child in by_child:
            raise ValueError("link with multiple parents: "+child)
        by_child[child] = joint
    results = {}
    for side in SIDES:
        target = side+"_wrist_yaw_link"
        link, chain, seen = target, [], set()
        while link != ROOT:
            if link in seen or link not in by_child:
                raise ValueError("invalid chain to "+target)
            seen.add(link)
            joint = by_child[link]
            chain.append(joint)
            link = joint.find("parent").attrib["link"]
        pose = np.eye(4)
        used = []
        for joint in reversed(chain):
            r,p,y = vector(joint,"origin","rpy","0 0 0")
            transform = np.eye(4)
            transform[:3,:3] = rotation((0,0,1),y) @ rotation((0,1,0),p) @ rotation((1,0,0),r)
            transform[:3,3] = vector(joint,"origin","xyz","0 0 0")
            if joint.get("type") != "fixed":
                name = joint.attrib["name"]
                if joint.get("type") not in ("revolute","continuous") or joint.find("mimic") is not None:
                    raise ValueError("unsupported joint in measured arm chain: "+name)
                transform[:3,:3] = transform[:3,:3] @ rotation(vector(joint,"axis","xyz","1 0 0"),angles[name])
                used.append(name)
            pose = pose @ transform
        if used != [side+"_"+part+"_joint" for part in ARM]:
            raise ValueError("arm chain disagrees with the SDK joint order: "+target)
        results[target] = pose
    return results


def compare(transform, expected):
    t,q = transform.translation,transform.rotation
    quat = np.array([q.x,q.y,q.z,q.w])
    xyz = np.array([t.x,t.y,t.z])
    if not np.isfinite(xyz).all() or not np.isfinite(quat).all() or abs(np.linalg.norm(quat)-1)>1e-6:
        raise ValueError("invalid ROS transform")
    x,y,z,w = quat / np.linalg.norm(quat)
    rot = np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                    [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                    [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    relative = expected[:3,:3].T @ rot
    error_angle = math.acos(float(np.clip((np.trace(relative)-1)/2,-1.,1.)))
    return {"position_m":xyz.tolist(), "orientation_xyzw":quat.tolist(),
            "independent_urdf_matrix":expected.tolist(),
            "translation_difference_m":float(np.linalg.norm(xyz-expected[:3,3])),
            "rotation_difference_rad":error_angle}


def replay(raw_urdf, angles, expected, result):
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer

    # Private names also prevent an unrelated publisher in the test domain from supplying a wrist.
    name = "g1_fk_"+uuid.uuid4().hex[:12]
    ns = "/"+name
    executable = Path(get_package_prefix("robot_state_publisher"))/"lib/robot_state_publisher/robot_state_publisher"
    rclpy.init()
    node = rclpy.create_node(name+"_fixture")
    buffer = Buffer()
    dynamic_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    static_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def dynamic(msg):
        for tr in msg.transforms:
            buffer.set_transform(tr,"robot_state_publisher")
    def fixed(msg):
        for tr in msg.transforms:
            buffer.set_transform_static(tr,"robot_state_publisher")
    node.create_subscription(TFMessage,ns+"/tf",dynamic,dynamic_qos)
    node.create_subscription(TFMessage,ns+"/tf_static",fixed,static_qos)
    publisher = node.create_publisher(JointState,ns+"/joint_states",10)
    process = None
    try:
        with tempfile.TemporaryDirectory() as tmp:
            params = Path(tmp)/"model.yaml"
            text = raw_urdf.decode("utf-8")
            # Literal YAML preserves the model exactly, including embedded quotes and XML tags.
            params.write_text("/**:\n  ros__parameters:\n    robot_description: |-\n"+
                              "\n".join("      "+line for line in text.splitlines())+"\n",encoding="utf-8")
            process = subprocess.Popen([str(executable),"--ros-args","--params-file",str(params),
                                        "-r","__ns:="+ns,"-r","/tf:="+ns+"/tf",
                                        "-r","/tf_static:="+ns+"/tf_static","-r","joint_states:="+ns+"/joint_states"])
            deadline = time.monotonic()+15
            while publisher.get_subscription_count()!=1 or not node.count_publishers(ns+"/tf"):
                if time.monotonic()>=deadline or process.poll() is not None:
                    raise RuntimeError("private joint replay subscriber unavailable")
                rclpy.spin_once(node,timeout_sec=.05)
            message = JointState()
            message.name=list(angles)
            message.position=list(angles.values())
            transforms = {}
            deadline = time.monotonic()+10
            retry_at = 0.0
            while len(transforms)<len(expected):
                if time.monotonic()>=deadline or process.poll() is not None:
                    raise RuntimeError("exact-stamp torso/wrist TF unavailable; received "+str(sorted(transforms)))
                # RSP can throttle duplicate timestamps. If graph discovery lost the first
                # TF sample, replay the same measured angles at a new fixture timestamp.
                if time.monotonic()>=retry_at:
                    stamp = node.get_clock().now()
                    message.header.stamp = stamp.to_msg()
                    result["replay_ros_stamp_ns"] = str(stamp.nanoseconds)
                    lookup_time = Time.from_msg(message.header.stamp)
                    transforms.clear()
                    publisher.publish(message)
                    retry_at = time.monotonic()+.75
                rclpy.spin_once(node,timeout_sec=.05)
                for target in expected:
                    if target not in transforms and buffer.can_transform(ROOT,target,lookup_time):
                        tr = buffer.lookup_transform(ROOT,target,lookup_time)
                        if tr.header.frame_id!=ROOT or tr.child_frame_id!=target or tr.header.stamp!=message.header.stamp:
                            raise ValueError("unexpected TF identity or replay time")
                        transforms[target] = compare(tr.transform,expected[target])
            result["wrists"] = transforms
            for row in transforms.values():
                if (row["translation_difference_m"] > TRANSLATION_TOLERANCE_M or
                        row["rotation_difference_rad"] > ROTATION_TOLERANCE_RAD):
                    raise AssertionError("independent URDF FK and ROS TF disagree")
    finally:
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        rclpy.shutdown()


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for name in ("urdf","snapshot","output"):
        ap.add_argument(name,type=Path)
    args=ap.parse_args()
    domain=os.getenv("ROS_DOMAIN_ID","")
    if not domain.isdigit() or int(domain)==0 or os.getenv("ROS_LOCALHOST_ONLY")!="1":
        ap.error("requires ROS_LOCALHOST_ONLY=1 and a nonzero isolated ROS_DOMAIN_ID")
    result={"passed":False,"reference_frame":ROOT,"ros_domain":domain,
            "method":"Single captured motor-state sample; independent XML/NumPy FK versus isolated ROS robot_state_publisher. Time assigned for replay only.",
            "limits":"No map-to-torso extrinsic, fingertip/tool pose, external ground truth, contact, or physical motion validation.",
            "translation_tolerance_m":TRANSLATION_TOLERANCE_M,"rotation_tolerance_rad":ROTATION_TOLERANCE_RAD}
    try:
        model=args.urdf.read_bytes()
        snapshot=args.snapshot.read_bytes()
        result.update(urdf_filename=args.urdf.name,urdf_sha256=hashlib.sha256(model).hexdigest(),
                      snapshot_filename=args.snapshot.name,snapshot_sha256=hashlib.sha256(snapshot).hexdigest())
        if result["urdf_sha256"]!=URDF_SHA256:
            raise ValueError("expected the verified 15-model rev_1_0 Inspire DFQ URDF")
        body,angles=capture(snapshot)
        result["capture"]={k:body[k] for k in ("tick","age_ms","count")}
        result["arm_feedback"]=[dict(index=i,name=n,position_rad=angles[n]) for i,n in enumerate(NAMES,15)]
        replay(model,angles,fk(model,angles),result)
        result["passed"]=True
    except Exception as exc:
        result["error"]=str(exc)
        raise
    finally:
        args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
