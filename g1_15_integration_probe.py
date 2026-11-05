"""Subscribe to fresh sensor samples; never create command publishers."""
import json
import time
import sys
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, JointState, PointCloud2
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

rclpy.init()
node=rclpy.create_node('g1_15_deployment_readonly_probe')
specs={
 '/sensors/g1/joint_states':JointState,
 '/sensors/g1/imu':Imu,
 '/sensors/depth/image_raw':Image,
 '/sensors/realsense/color/image_raw':Image,
 '/sensors/realsense/imu':Imu,
 '/sensors/livox/points':PointCloud2,
 '/sensors/livox/imu':Imu,
 '/sensors/odometry/filtered':Odometry,
 '/Odometry_to_base_link':Odometry,
 '/tf':TFMessage,
}
results={name:{'samples':0,'unique_stamps':set(),'frame_ids':set()} for name in specs}
subscriptions=[]
def callback(name,message):
 state=results[name];state['samples']+=1
 if hasattr(message,'header'):
  state['unique_stamps'].add((message.header.stamp.sec,message.header.stamp.nanosec))
  state['frame_ids'].add(message.header.frame_id)
 if hasattr(message,'transforms'):
  state['transforms']=sorted(set(state.get('transforms',[])) | {t.header.frame_id+' -> '+t.child_frame_id for t in message.transforms})
for name,cls in specs.items():
 subscriptions.append(node.create_subscription(cls,name,lambda msg,n=name:callback(n,msg),qos_profile_sensor_data))
end=time.monotonic()+(float(sys.argv[1]) if len(sys.argv)>1 else 20)
while time.monotonic()<end:
 rclpy.spin_once(node,timeout_sec=.1)
for state in results.values():
 state['unique_stamps']=len(state['unique_stamps']);state['frame_ids']=sorted(state['frame_ids'])
print(json.dumps(results,indent=2),flush=True)
node.destroy_node();rclpy.shutdown()
