"""Query MoveIt state validity for sampled archived arm feedback, no Gazebo."""
import argparse
import json
from pathlib import Path
from zipfile import ZipFile

import rclpy
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--docs-root', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()

selected = []
source_counts = {}
for trial_id in (46, 47, 48):
    archive = args.docs_root / f'integrated_trial_{trial_id}/raw_records.zip'
    phase_first = {}
    regular = []
    count = 0
    with ZipFile(archive) as zip_file:
        with zip_file.open('manipulation/contacts/trace.jsonl') as trace:
            for line in trace:
                row = json.loads(line)
                if row.get('kind') != 'target':
                    continue
                count += 1
                phase_first.setdefault(row.get('phase', 'unknown'), row)
                if count % 50 == 1:
                    regular.append(row)
    source_counts[str(trial_id)] = count
    rows = {row['source_stamp_ns']: row for row in regular + list(phase_first.values())}
    selected.extend((trial_id, row) for row in rows.values())

rclpy.init()
node = rclpy.create_node('offline_collision_probe')
client = node.create_client(GetStateValidity, '/check_state_validity')
if not client.wait_for_service(timeout_sec=20):
    raise SystemExit('MoveIt /check_state_validity unavailable')

results = []
for trial_id, row in selected:
    request = GetStateValidity.Request()
    request.group_name = 'alpha5'
    request.robot_state = RobotState()
    request.robot_state.is_diff = True
    request.robot_state.joint_state = JointState()
    request.robot_state.joint_state.name = list(row['joints'])
    request.robot_state.joint_state.position = list(row['joints'].values())
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    if not future.done() or future.result() is None:
        raise RuntimeError(f'State validity query failed for {trial_id}, {row["source_stamp_ns"]}')
    response = future.result()
    contacts = sorted({(c.contact_body_1, c.contact_body_2) for c in response.contacts})
    results.append({'trial': trial_id, 'sim_stamp_ns': row['source_stamp_ns'],
                    'phase': row.get('phase'), 'valid': bool(response.valid),
                    'contacts': contacts})

summary = {
    'scope': 'detached-object arm-group state validity on sampled feedback; no continuous-path or payload collision proof',
    'sampling': 'first row per phase plus every 50th target feedback row',
    'source_target_counts': source_counts,
    'queries': len(results),
    'invalid': [row for row in results if not row['valid']],
    'per_trial': {str(i): {'queries': sum(row['trial'] == i for row in results),
                           'invalid': sum(row['trial'] == i and not row['valid'] for row in results)}
                  for i in (46, 47, 48)},
    'results': results,
}
args.output.write_text(json.dumps(summary, indent=2) + '\n')
print('queries=', summary['queries'], 'invalid=', len(summary['invalid']),
      'per_trial=', summary['per_trial'], flush=True)
for row in summary['invalid'][:10]:
    print(row, flush=True)

node.destroy_node()
rclpy.shutdown()
