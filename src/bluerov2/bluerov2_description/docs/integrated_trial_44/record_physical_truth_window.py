#!/usr/bin/env python3
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from geometry_msgs.msg import Pose
from std_msgs.msg import String
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

parser=argparse.ArgumentParser(description='Record one physical transport-to-release trial and post-release Gazebo truth.')
parser.add_argument('--output',required=True)
parser.add_argument('--goal-base',type=float,nargs=3,default=[.55,.20,-.12])
parser.add_argument('--timeout',type=float,default=600.)
args=parser.parse_args()
if not math.isfinite(args.timeout) or args.timeout<=0 or not all(math.isfinite(v) for v in args.goal_base): parser.error('Time and coordinates must be finite; timeout must be positive')
output=Path(args.output)
if output.exists(): parser.error('Output already exists; use a unique trial path')
output.parent.mkdir(parents=True,exist_ok=True)
rclpy.init(args=[])
node = rclpy.create_node('placement_event_observer')
base = None
base_received = None
attached = False
detached_at = None
samples = []
events = []
def on_base(msg):
    global base, base_received
    base = msg
    base_received = time.monotonic()
def on_state(msg):
    global attached, detached_at
    events.append({'state': msg.data, 'received_wall': time.monotonic()})
    if msg.data == 'payload_scene_added':
        attached = True
    if msg.data == 'released' and attached and detached_at is None:
        detached_at = time.monotonic()
def on_target(msg):
    if detached_at is None or base is None:
        return
    now = time.monotonic()
    if now - base_received > .2:
        return
    p = base.position
    q = base.orientation
    vx, vy, vz = msg.position.x-p.x, msg.position.y-p.y, msg.position.z-p.z
    qx,qy,qz,qw = -q.x,-q.y,-q.z,q.w
    tx,ty,tz = 2*(qy*vz-qz*vy),2*(qz*vx-qx*vz),2*(qx*vy-qy*vx)
    xyz = [vx+qw*tx+qy*tz-qz*ty,vy+qw*ty+qz*tx-qx*tz,vz+qw*tz+qx*ty-qy*tx]
    samples.append({'after_detach_wall_s': now-detached_at, 'base_pose_age_wall_s': now-base_received,
                    'object_in_base_m': xyz, 'error_to_command_m': math.dist(xyz,args.goal_base)})
subs = [node.create_subscription(Pose,'/bluerov2/pose_gt',on_base,qos_profile_sensor_data),
        node.create_subscription(Pose,'/bluerov2/target_pose_gt',on_target,qos_profile_sensor_data),
        node.create_subscription(String,'/bluerov2/manipulation_phase',on_state, QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))]
try:
    deadline = time.monotonic()+args.timeout
    while time.monotonic()<deadline and (detached_at is None or time.monotonic()-detached_at<2.2):
        rclpy.spin_once(node,timeout_sec=.05)
    result = {'goal_base_m':args.goal_base,'observed_transport_and_release':attached and detached_at is not None,'events':events,'samples':samples,'note':'Physical-mode phase events only trigger measurement; no Gazebo attachment inferred. Truth topics lack source timestamps, reception pairing only.'}
    output.write_text(json.dumps(result,indent=2))
    print(json.dumps({'observed_transport_and_release':attached and detached_at is not None,'events':events,'sample_count':len(samples),'first':samples[0] if samples else None,'last':samples[-1] if samples else None}),flush=True)
    if not (attached and detached_at is not None and samples): raise RuntimeError('Trial release evidence incomplete; inspect saved output')
finally:
    node.destroy_node()
    rclpy.shutdown()
