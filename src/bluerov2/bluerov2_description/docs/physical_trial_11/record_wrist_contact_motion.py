"""Observe held sphere center and jaw contact locations using source-time TF."""
from collections import deque
import argparse
import json
from pathlib import Path
import sys
import time

import rclpy
import tf2_geometry_msgs
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0,'/home/qx012/underwater_ws/src/bluerov2/bluerov2_description/scripts')
from contact_confirmation import BilateralContactConfirmation

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('trial', type=Path)
args = parser.parse_args()
fingers = ['bluerov2/alpha5_rs1_130_link','bluerov2/alpha5_rs1_139_link']
gate = BilateralContactConfirmation('carry_sphere_test', fingers)
rclpy.init(args=[])
node = rclpy.create_node('wrist_contact_motion_audit')
node.set_parameters([Parameter('use_sim_time',value=True)])
buffer = Buffer()
listener = TransformListener(buffer,node)
contact_samples = deque(maxlen=500)
truth_samples = deque(maxlen=500)
def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
def observe_contacts(msg):
    if msg.contacts:
        contact_samples.append(msg)
def observe_truth(msg):
    truth_samples.append(msg)
subs = [
    node.create_subscription(Contacts,'/bluerov2/target_contacts',observe_contacts,qos_profile_sensor_data),
    node.create_subscription(PoseStamped,'/bluerov2/target_pose_gt_stamped',observe_truth,qos_profile_sensor_data),
]
def transform(values, header, target):
    point = PointStamped()
    point.header.frame_id = 'world'
    point.header.stamp = header.stamp
    point.point.x, point.point.y, point.point.z = values
    q = buffer.transform(point,target).point
    return [q.x,q.y,q.z]
last_ns = 0
count = 0
try:
    with (args.trial / 'wrist_contacts.jsonl').open('x') as stream:
        deadline = time.monotonic() + 900
        next_sample = time.monotonic()
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if time.monotonic() < next_sample:
                continue
            next_sample = time.monotonic() + .1
            try:
                if json.loads((args.trial/'run.json').read_text())['status'] != 'running':
                    break
            except (FileNotFoundError, json.JSONDecodeError):
                continue
            cutoff = node.get_clock().now().nanoseconds - 100_000_000
            msg = next((m for m in reversed(contact_samples) if last_ns < stamp(m) <= cutoff),None)
            if msg is None or cutoff - stamp(msg) > 250_000_000:
                continue
            estimate = gate.estimate_sphere_center(msg.contacts,.015)
            if estimate is None:
                continue
            residual, center = estimate
            try:
                wrist = transform(center,msg.header,'bluerov2/alpha5_m1_link')
                tips = {}
                for contact in msg.contacts:
                    finger = gate.matching_finger(contact.collision1.name,contact.collision2.name)
                    if finger:
                        tips.setdefault(finger,[]).extend(transform((p.x,p.y,p.z),msg.header,finger) for p in contact.positions)
            except TransformException:
                continue
            sample = {'source_stamp_ns':stamp(msg), 'wall_unix_s':time.time(), 'normal_disagreement_m':residual,
                      'center_in_wrist_m':wrist, 'tip_contacts_in_link_m':tips}
            truth = min(truth_samples,key=lambda p:abs(stamp(p)-stamp(msg)), default=None)
            if truth is not None and abs(stamp(truth)-stamp(msg)) <= 5_000_000:
                p = truth.pose.position
                try:
                    sample['truth_in_wrist_m'] = transform((p.x,p.y,p.z),truth.header,'bluerov2/alpha5_m1_link')
                    sample['truth_stamp_ns'] = stamp(truth)
                except TransformException:
                    pass
            stream.write(json.dumps(sample)+'\n')
            stream.flush()
            last_ns = stamp(msg)
            count += 1
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps({'samples':count}))
