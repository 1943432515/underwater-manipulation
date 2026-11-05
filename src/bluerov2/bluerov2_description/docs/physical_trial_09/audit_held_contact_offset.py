from bisect import bisect_left
import json
import math
from pathlib import Path
import statistics
import sys
import time

import rclpy
import tf2_geometry_msgs
from geometry_msgs.msg import PoseStamped
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, '/home/qx012/underwater_ws/src/bluerov2/bluerov2_description/scripts')
from contact_confirmation import BilateralContactConfirmation

gate = BilateralContactConfirmation('carry_sphere_test', ['bluerov2/alpha5_rs1_130_link','bluerov2/alpha5_rs1_139_link'])
rclpy.init(args=[])
node = rclpy.create_node('held_sphere_offset_audit')
node.set_parameters([Parameter('use_sim_time',value=True)])
buffer = Buffer()
listener = TransformListener(buffer,node)
contacts = []
targets = {}
def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
def on_contact(msg):
    if len(contacts) < 12000:
        contacts.append(msg)
def on_target(msg):
    targets[stamp(msg)] = msg
subs = [
    node.create_subscription(Contacts,'/bluerov2/target_contacts',on_contact,qos_profile_sensor_data),
    node.create_subscription(PoseStamped,'/bluerov2/target_pose_gt_stamped',on_target,qos_profile_sensor_data),
]
try:
    deadline = time.monotonic() + 5.
    while time.monotonic() < deadline:
        rclpy.spin_once(node,timeout_sec=.05)
    times = sorted(targets)
    errors = []
    base_errors = []
    relative = []
    gaps = []
    for msg in contacts:
        ns = stamp(msg)
        idx = bisect_left(times,ns)
        nearby = times[max(0,idx-1):idx+1]
        if not nearby:
            continue
        nearest = min(nearby,key=lambda value:abs(ns-value))
        if abs(ns-nearest)>5_000_000:
            continue
        estimate = gate.estimate_sphere_center(msg.contacts,.015)
        if estimate is None:
            continue
        _, xyz = estimate
        truth = targets[nearest]
        point = truth.pose.position
        errors.append(math.dist(xyz,(point.x,point.y,point.z)))
        # Preserve the independent truth stamp for the same-time frame transforms.
        truth.header.frame_id = 'world'
        try:
            p = buffer.transform(truth,'bluerov2/base_link').pose.position
            w = buffer.transform(truth,'bluerov2/alpha5_m1_link').pose.position
        except TransformException:
            continue
        base_errors.append(math.dist((p.x,p.y,p.z),(.55,.2,-.12)))
        relative.append([w.x,w.y,w.z])
        gaps.append(abs(ns-nearest))
    result = {'contact_messages':len(contacts),'target_samples':len(times),
              'matched_normal_center_samples':len(errors),
              'median_contact_center_world_error_m':statistics.median(errors) if errors else None,
              'max_contact_center_world_error_m':max(errors) if errors else None,
              'same_time_tf_samples':len(relative),
              'median_actual_error_in_base_m':statistics.median(base_errors) if base_errors else None,
              'median_truth_center_in_wrist_m':[statistics.median(axis) for axis in zip(*relative)] if relative else None,
              'max_paired_contact_truth_stamp_gap_ns':max(gaps) if gaps else None,
              'note':'Stationary held state after trial 09. Passive only. Nearest target truth within 5 ms, source-stamped TF at target truth time.'}
    print(json.dumps(result,indent=2))
finally:
    node.destroy_node()
    rclpy.shutdown()
