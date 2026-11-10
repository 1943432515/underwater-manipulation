"""Replay every archived carrying feedback state with its measured attached sphere."""
import argparse
from bisect import bisect_right
import json
from pathlib import Path
import re
from zipfile import ZipFile

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, RobotState
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--docs-root', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()

parent = 'bluerov2/alpha5_m1_link'
touch_links = [parent, 'bluerov2/alpha5_rs1_124_link',
               'bluerov2/alpha5_rs1_130_link', 'bluerov2/alpha5_rs1_139_link',
               'bluerov2/alpha5_tcp']
pattern = re.compile(r'\[INFO\] \[([0-9.]+)\].*Contact sphere center in '
                     r'bluerov2/alpha5_m1_link: \(([^)]+)\)')
selected = []
offset_counts = {}
for trial_id in (46, 47, 48):
    root = args.docs_root / f'integrated_trial_{trial_id}'
    log = (root / 'manipulation/mission.txt').read_text()
    offsets = [(float(stamp), [float(v) for v in values.split(',')])
               for stamp, values in pattern.findall(log)]
    if not offsets:
        raise RuntimeError(f'No measured contact offset: trial {trial_id}')
    offset_counts[str(trial_id)] = len(offsets)
    stamps = [stamp for stamp, _ in offsets]
    with ZipFile(root / 'raw_records.zip') as archive:
        with archive.open('manipulation/contacts/trace.jsonl') as trace:
            for line in trace:
                row = json.loads(line)
                if row.get('kind') != 'target' or row.get('phase') != 'payload_scene_added':
                    continue
                index = bisect_right(stamps, row['wall_unix_s']) - 1
                if index < 0:
                    raise RuntimeError(f'Payload trace predates first measured offset: trial {trial_id}')
                selected.append((trial_id, row, offsets[index][1]))

midpoints = []
for (trial_a, row_a, offset_a), (trial_b, row_b, offset_b) in zip(selected, selected[1:]):
    gap_ns = row_b['source_stamp_ns'] - row_a['source_stamp_ns']
    if trial_a != trial_b or not (0 < gap_ns <= 100_000_000) or offset_a != offset_b:
        continue
    if row_a['joints'].keys() != row_b['joints'].keys():
        continue
    midpoint = {'source_stamp_ns': (row_a['source_stamp_ns'] + row_b['source_stamp_ns']) // 2,
                'joints': {name: (value + row_b['joints'][name]) / 2
                           for name, value in row_a['joints'].items()}}
    midpoints.append((trial_a, midpoint, offset_a))
if len(midpoints) < 100:
    raise RuntimeError('Too few interpolated carrying states')


def make_request(row, offset, radius):
    request = GetStateValidity.Request()
    request.group_name = 'alpha5'
    request.robot_state = RobotState()
    request.robot_state.is_diff = True
    request.robot_state.joint_state = JointState()
    request.robot_state.joint_state.name = list(row['joints'])
    request.robot_state.joint_state.position = list(row['joints'].values())
    attached = AttachedCollisionObject()
    attached.link_name = parent
    attached.touch_links = touch_links
    attached.object = CollisionObject()
    attached.object.header.frame_id = parent
    attached.object.id = 'carry_sphere_test'
    attached.object.operation = CollisionObject.ADD
    attached.object.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[radius])]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = offset
    pose.orientation.w = 1.0
    attached.object.primitive_poses = [pose]
    request.robot_state.attached_collision_objects = [attached]
    return request


rclpy.init()
node = rclpy.create_node('offline_attached_payload_probe')
client = node.create_client(GetStateValidity, '/check_state_validity')
if not client.wait_for_service(timeout_sec=20):
    raise SystemExit('MoveIt /check_state_validity unavailable')


def call(request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    if not future.done() or future.result() is None:
        raise RuntimeError('MoveIt state validity query failed')
    response = future.result()
    contacts = sorted({(c.contact_body_1, c.contact_body_2) for c in response.contacts})
    return bool(response.valid), contacts


control_trial, control_row, control_offset = selected[0]
control_valid, control_contacts = call(make_request(control_row, control_offset, 0.5))
if control_valid or not control_contacts:
    raise RuntimeError('Oversized-sphere positive control was not detected; payload queries are inconclusive')

results = []
for trial_id, row, offset, sample_type in (
    [(trial_id, row, offset, 'feedback') for trial_id, row, offset in selected] +
    [(trial_id, row, offset, 'interpolated_midpoint') for trial_id, row, offset in midpoints]
):
    valid, contacts = call(make_request(row, offset, 0.015))
    results.append({'trial': trial_id, 'sim_stamp_ns': row['source_stamp_ns'],
                    'sample_type': sample_type, 'valid': valid, 'contacts': contacts})

summary = {
    'scope': 'archived carrying feedback and joint-space midpoints with measured 15 mm attached sphere in standalone MoveIt scene; no continuous-path or Gazebo collision proof',
    'source': 'trial mission.txt contact center offsets and raw_records.zip contact trace',
    'offset_measurement_counts': offset_counts,
    'positive_control': {'radius_m': 0.5, 'trial': control_trial,
                         'valid': control_valid, 'contacts': control_contacts},
    'feedback_queries': len(selected),
    'interpolated_midpoint_queries': len(midpoints),
    'queries': len(results),
    'invalid': [row for row in results if not row['valid']],
    'per_trial': {str(i): {'feedback_queries': sum(row['trial'] == i and row['sample_type'] == 'feedback' for row in results),
                           'interpolated_midpoint_queries': sum(row['trial'] == i and row['sample_type'] == 'interpolated_midpoint' for row in results),
                           'queries': sum(row['trial'] == i for row in results),
                           'invalid': sum(row['trial'] == i and not row['valid'] for row in results)}
                  for i in (46, 47, 48)},
    'results': results,
}
args.output.write_text(json.dumps(summary, indent=2) + '\n')
print('positive_control_valid=', control_valid, 'contacts=', control_contacts[:5],
      'queries=', summary['queries'], 'invalid=', len(summary['invalid']),
      'per_trial=', summary['per_trial'], flush=True)
for row in summary['invalid'][:10]:
    print(row, flush=True)

node.destroy_node()
rclpy.shutdown()
