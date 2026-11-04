#!/usr/bin/env python3
"""Passive approach trace: source-stamped target, jaw states and sparse raw images."""
import argparse
import json
from pathlib import Path
import signal
import time
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image,JointState
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir',required=True)
parser.add_argument('--seconds',type=float,default=600.)
args=parser.parse_args()
if args.seconds<=0:parser.error('Duration must be positive')
out=Path(args.output_dir)
out.mkdir(parents=True,exist_ok=False)
(out/'images').mkdir()
rclpy.init(args=[])
n=rclpy.create_node('approach_trace_recorder')
n.set_parameters([Parameter('use_sim_time',value=True)])
bridge=CvBridge()
stream=(out/'trace.jsonl').open('w')
stop=False
joint_state=None
last_truth_wall=0.
last_image_wall=0.
counts={'target_samples':0,'images':0,'grasp_events':0}
first=None
last=None
started=time.time()
def write(data):
    data['received_wall_unix_s']=time.time()
    stream.write(json.dumps(data)+'\n')
    stream.flush()
def stamp(msg):return msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
def on_joint(msg):
    global joint_state
    joint_state=msg
def on_target(msg):
    global last_truth_wall,first,last
    now=time.monotonic()
    if now-last_truth_wall<.05:return
    last_truth_wall=now
    p=msg.pose.position
    xyz=[p.x,p.y,p.z]
    if first is None:first=xyz
    last=xyz
    data={'kind':'target','source_stamp_ns':stamp(msg),'frame_id':msg.header.frame_id,'xyz':xyz}
    if joint_state is not None:
        values=dict(zip(joint_state.name,joint_state.position))
        data['joint_stamp_ns']=stamp(joint_state)
        data['arm_and_jaw_positions']={k:v for k,v in values.items() if k.startswith('bluerov2/alpha5_axis_') or k.endswith(('rs1_130_joint','rs1_139_joint'))}
    write(data)
    counts['target_samples']+=1
def on_image(msg):
    global last_image_wall
    now=time.monotonic()
    if now-last_image_wall<.5:return
    last_image_wall=now
    name=f'{counts["images"]:05d}_{stamp(msg)}.png'
    path=out/'images'/name
    if not cv2.imwrite(str(path),bridge.imgmsg_to_cv2(msg,'bgr8')):raise RuntimeError('Image write failed')
    write({'kind':'image','source_stamp_ns':stamp(msg),'file':'images/'+name})
    counts['images']+=1
def on_grasp(msg):
    write({'kind':'grasp_state','state':msg.data})
    counts['grasp_events']+=1
def halt(*unused):
    global stop
    stop=True
subs=[n.create_subscription(PoseStamped,'/bluerov2/target_pose_gt_stamped',on_target,qos_profile_sensor_data),
      n.create_subscription(JointState,'/bluerov2/joint_states',on_joint,qos_profile_sensor_data),
      n.create_subscription(Image,'/bluerov2/image',on_image,qos_profile_sensor_data),
      n.create_subscription(String,'/bluerov2/grasp_state',on_grasp,10)]
signal.signal(signal.SIGTERM,halt)
signal.signal(signal.SIGINT,halt)
try:
    deadline=time.monotonic()+args.seconds
    while not stop and rclpy.ok() and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.05)
finally:
    stream.close()
    result={'started_wall_unix_s':started,'finished_wall_unix_s':time.time(),'counts':counts,
            'first_target_xyz':first,'last_target_xyz':last,'stop_requested':stop,
            'note':'Passive observations; no contact event sensor. Image/target source stamps and received joint stamps retained, not forced synchronous.'}
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result),flush=True)
    n.destroy_node();rclpy.shutdown()
