#!/usr/bin/env python3
"""Compare image-stamped detections to nearby source-stamped Gazebo truth."""
import argparse
from collections import deque
import copy
import json
import math
from pathlib import Path
import statistics
import time
import rclpy
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
import tf2_geometry_msgs
from tf2_ros import Buffer,TransformListener,TransformException

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output',required=True)
parser.add_argument('--detection-topic',default='/bluerov2/detected_object_pose')
parser.add_argument('--seconds',type=float,default=5.)
parser.add_argument('--max-pair-dt',type=float,default=.005)
args=parser.parse_args()
if args.seconds<=0 or args.max_pair_dt<=0 or not all(math.isfinite(v) for v in [args.seconds,args.max_pair_dt]): parser.error('Durations must be finite and positive')
output=Path(args.output)
if output.exists(): parser.error('Output exists')
rclpy.init(args=[])
n=rclpy.create_node('image_timestamp_detection_audit')
n.set_parameters([Parameter('use_sim_time',value=True)])
buffer=Buffer()
listener=TransformListener(buffer,n)
truth=deque(maxlen=10000)
pending=deque(maxlen=100)
samples=[]
counts={'detections':0,'duplicate_stamps':0,'truth_frame_rejected':0,'unpaired':0,'tf_unavailable':0}
last_stamp=None
def ns(msg): return msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
def on_truth(msg):
    if msg.header.frame_id not in ('ocean','world'):
        counts['truth_frame_rejected']+=1
        return
    truth.append((ns(msg),copy.deepcopy(msg.pose)))
def on_detection(msg):
    global last_stamp
    counts['detections']+=1
    stamp=ns(msg)
    if stamp==last_stamp:
        counts['duplicate_stamps']+=1
        return
    last_stamp=stamp
    pending.append((copy.deepcopy(msg),time.monotonic()))
def process():
    if not truth: return
    for _ in range(len(pending)):
        detection,received=pending.popleft()
        stamp=ns(detection)
        if truth[-1][0]<stamp:
            if time.monotonic()-received<1.: pending.append((detection,received))
            else: counts['unpaired']+=1
            continue
        matched,pose=min(truth,key=lambda entry:abs(entry[0]-stamp))
        dt=(matched-stamp)/1e9
        if abs(dt)>args.max_pair_dt:
            counts['unpaired']+=1
            continue
        try:
            estimated=buffer.transform(detection,'world')
        except TransformException:
            if time.monotonic()-received<1.: pending.append((detection,received))
            else: counts['tf_unavailable']+=1
            continue
        p=estimated.pose.position
        q=pose.position
        estimate=[p.x,p.y,p.z]
        actual=[q.x,q.y,q.z]
        if not all(math.isfinite(v) for v in estimate+actual): continue
        samples.append({'image_stamp_ns':stamp,'truth_stamp_ns':matched,'truth_minus_image_s':dt,
                        'estimate_world_m':estimate,'truth_world_m':actual,
                        'position_error_m':math.dist(estimate,actual)})
subs=[n.create_subscription(PoseStamped,'/bluerov2/target_pose_gt_stamped',on_truth,qos_profile_sensor_data),
      n.create_subscription(PoseStamped,args.detection_topic,on_detection,10)]
timer=n.create_timer(.05,process)
try:
    deadline=time.monotonic()+args.seconds
    while rclpy.ok() and time.monotonic()<deadline: rclpy.spin_once(n,timeout_sec=.05)
    process()
    result={'detection_topic':args.detection_topic,'counts':counts,'sample_count':len(samples),'max_allowed_pair_dt_s':args.max_pair_dt,
            'note':'Truth header ocean is Gazebo world ocean; coordinates mapped to TF world. Estimate uses image-capture-time TF. Nearest source timestamps, not reception pairing.',
            'samples':samples}
    if samples:
        errors=[s['position_error_m'] for s in samples]
        result.update(median_error_m=statistics.median(errors),mean_error_m=statistics.mean(errors),max_error_m=max(errors),
                      max_observed_pair_dt_s=max(abs(s['truth_minus_image_s']) for s in samples))
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k!='samples'},indent=2))
    if not samples: raise RuntimeError('No matched detection/truth samples; inspect counters')
finally:
    n.destroy_node()
    rclpy.shutdown()
