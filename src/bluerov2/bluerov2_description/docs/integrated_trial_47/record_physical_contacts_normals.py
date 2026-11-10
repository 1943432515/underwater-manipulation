"""Passive contact, joint and target recorder; no service or action commands."""
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.parameter import Parameter
from ros_gz_interfaces.msg import Contacts, Entity
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

import argparse
import signal
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir',required=True)
parser.add_argument('--timeout',type=float,default=900.)
args=parser.parse_args()
out=Path(args.output_dir)
out.mkdir(exist_ok=False)
stream=(out/'trace.jsonl').open('w')
rclpy.init(args=[])
n=rclpy.create_node('physical_contact_recorder')
n.set_parameters([Parameter('use_sim_time',value=True)])
phase='initializing'; joints={}; truth=None; truth_count=0; contact_count=0; heartbeat_count=0; attached=False
last_truth_write=0.; last_empty_write=0.
result={'note':'Passive independent telemetry; phase events are from task, not proof of success.'}
def stamp(msg):return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
def write(data):
    data.update(wall_unix_s=time.time(),phase=phase)
    stream.write(json.dumps(data)+'\n');stream.flush()
def on_joint(msg):
    global joints
    joints={name:value for name,value in zip(msg.name,msg.position) if 'alpha5_' in name}
def on_truth(msg):
    global truth,truth_count,last_truth_write
    p=msg.pose.position;truth=[p.x,p.y,p.z];truth_count+=1
    if time.monotonic()-last_truth_write>.05:
        last_truth_write=time.monotonic();write({'kind':'target','source_stamp_ns':stamp(msg),'xyz':truth,'joints':joints})
def vector(v):return [v.x,v.y,v.z]
def on_contacts(msg):
    global contact_count,heartbeat_count,last_empty_write
    heartbeat_count+=1
    contacts=[]
    for v in msg.contacts:
        contacts.append({'collision1':v.collision1.name,'collision2':v.collision2.name,'depths':list(v.depths),
                         'positions':[vector(p) for p in v.positions], 'normals':[vector(p) for p in v.normals],
                         'wrenches':[{'body1':w.body_1_name.data,'force1':vector(w.body_1_wrench.force),
                                      'body2':w.body_2_name.data,'force2':vector(w.body_2_wrench.force)} for w in v.wrenches]})
    contact_count+=len(contacts)
    if contacts or time.monotonic()-last_empty_write>.2:
        last_empty_write=time.monotonic();write({'kind':'contacts','source_stamp_ns':stamp(msg),'contacts':contacts,'frame_id':msg.header.frame_id,'joints':joints,'target_xyz':truth})
def on_state(msg):
    global attached
    write({'kind':'grasp_state','state':msg.data})
    if msg.data=='attached':attached=True
subs=[n.create_subscription(JointState,'/bluerov2/joint_states',on_joint,10),
      n.create_subscription(PoseStamped,'/bluerov2/target_pose_gt_stamped',on_truth,qos_profile_sensor_data),
      n.create_subscription(Contacts,'/bluerov2/target_contacts',on_contacts,qos_profile_sensor_data),
      n.create_subscription(String,'/bluerov2/grasp_state',on_state,10)]

def on_phase(msg):
    global phase
    phase=msg.data
    write({'kind':'phase','value':phase})
phase_sub=n.create_subscription(String,'/bluerov2/manipulation_phase',on_phase, QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
stop=False
def halt(*unused):
    global stop
    stop=True
signal.signal(signal.SIGTERM,halt)
signal.signal(signal.SIGINT,halt)
try:
    deadline=time.monotonic()+args.timeout
    while not stop and time.monotonic()<deadline:
        rclpy.spin_once(n,timeout_sec=.05)
finally:
    result.update(contact_pairs=contact_count,contact_messages=heartbeat_count,unexpected_attached_event=attached)
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    stream.close();n.destroy_node();rclpy.shutdown()
