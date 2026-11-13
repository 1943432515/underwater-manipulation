"""Record passive source-time target truth across jaw release."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time
from trial_manifest import trial_has_ended

import rclpy
from rclpy.time import Time
import tf2_geometry_msgs
from geometry_msgs.msg import PoseStamped
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('trial', type=Path)
parser.add_argument('--goal-base', type=float, nargs=3, default=[.55, .2, -.12])
args = parser.parse_args()
if not all(math.isfinite(value) for value in args.goal_base):
    parser.error('Goal base coordinates must be finite')
rclpy.init(args=[])
node = rclpy.create_node('source_time_release_truth')
node.set_parameters([Parameter('use_sim_time', value=True)])
buffer = Buffer()
listener = TransformListener(buffer, node)
truth = deque(maxlen=1500)
started = None
released = None
def observe_phase(msg):
    global started, released
    if msg.data == 'release_started':
        started = node.get_clock().now().nanoseconds
    if msg.data == 'released':
        released = node.get_clock().now().nanoseconds
def observe_truth(msg):
    truth.append(msg)
def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
subs = [
    node.create_subscription(String, '/bluerov2/manipulation_phase', observe_phase, QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
    node.create_subscription(PoseStamped, '/bluerov2/target_pose_gt_stamped', observe_truth, qos_profile_sensor_data),
]
last_ns = 0
count = 0
next_status_check = 0.0
try:
    with (args.trial / 'release_source_truth.jsonl').open('x') as stream:
        deadline = time.monotonic() + 900
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.03)
            now_ns = node.get_clock().now().nanoseconds
            if released is not None and now_ns >= released + 2_250_000_000:
                break
            now = time.monotonic()
            if released is None and now >= next_status_check:
                next_status_check = now + .5
                try:
                    if trial_has_ended(args.trial / 'run.json'):
                        break
                except json.JSONDecodeError:
                    pass
            if started is None:
                continue
            try:
                latest_tf = buffer.lookup_transform('bluerov2/base_link', 'world', Time())
            except TransformException:
                continue
            # Keep the first sample before separation, even when the TF stream lags truth.
            earliest = max(started - 200_000_000, last_ns + 50_000_000)
            latest = min(stamp(latest_tf), now_ns)
            msg = next((v for v in truth if earliest <= stamp(v) <= latest), None)
            if msg is None:
                continue
            msg.header.frame_id = 'world'
            try:
                base = buffer.transform(msg,'bluerov2/base_link').pose.position
            except TransformException:
                continue
            p = msg.pose.position
            coords = [base.x,base.y,base.z]
            stream.write(json.dumps({'source_stamp_ns':stamp(msg),'target_world_m':[p.x,p.y,p.z],
                                     'target_in_base_m':coords,'error_to_goal_m':math.dist(coords,args.goal_base),
                                     'release_start_observed_sim_ns':started,'release_ack_observed_sim_ns':released})+'\n')
            stream.flush()
            last_ns = stamp(msg)
            count += 1
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps({'source_time_samples':count,'release_start_sim_ns':started,'release_ack_sim_ns':released}))
