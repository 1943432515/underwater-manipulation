"""Replan archived pregrasp-to-grasp joint goals in the new MoveIt model."""
import argparse
import json
from pathlib import Path
from zipfile import ZipFile

import rclpy
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan, GetStateValidity
from sensor_msgs.msg import JointState


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--docs-root', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()

joint_names = [f'bluerov2/alpha5_axis_{axis}' for axis in 'edcb']
records = []
for trial_id in (46, 47, 48):
    root = args.docs_root / f'integrated_trial_{trial_id}'
    chosen = {}
    with ZipFile(root / 'raw_records.zip') as archive:
        with archive.open('manipulation/contacts/trace.jsonl') as trace:
            for line in trace:
                row = json.loads(line)
                if row.get('kind') == 'target' and row.get('phase') in ('visual_lock_acquired', 'closing'):
                    chosen.setdefault(row['phase'], row)
                if len(chosen) == 2:
                    break
    if len(chosen) != 2:
        raise RuntimeError(f'Missing pregrasp/grasp feedback: trial {trial_id}')
    records.append((trial_id, chosen['visual_lock_acquired'], chosen['closing']))

rclpy.init()
node = rclpy.create_node('offline_planned_path_probe')
plan_client = node.create_client(GetMotionPlan, '/plan_kinematic_path')
validity_client = node.create_client(GetStateValidity, '/check_state_validity')
for client, name in ((plan_client, 'plan_kinematic_path'), (validity_client, 'check_state_validity')):
    if not client.wait_for_service(timeout_sec=20):
        raise SystemExit(f'MoveIt /{name} unavailable')


def call(client, request, timeout):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done() or future.result() is None:
        raise RuntimeError('MoveIt service call timed out or failed')
    return future.result()


results = []
for trial_id, start, goal in records:
    request = GetMotionPlan.Request()
    plan = request.motion_plan_request
    plan.group_name = 'alpha5'
    plan.pipeline_id = 'ompl'
    plan.num_planning_attempts = 3
    plan.allowed_planning_time = 15.0
    plan.max_velocity_scaling_factor = 0.10
    plan.max_acceleration_scaling_factor = 0.10
    plan.start_state = RobotState()
    plan.start_state.is_diff = True
    plan.start_state.joint_state = JointState()
    plan.start_state.joint_state.name = list(start['joints'])
    plan.start_state.joint_state.position = list(start['joints'].values())
    constraints = Constraints()
    for name in joint_names:
        joint = JointConstraint()
        joint.joint_name = name
        joint.position = goal['joints'][name]
        joint.tolerance_above = 0.01
        joint.tolerance_below = 0.01
        joint.weight = 1.0
        constraints.joint_constraints.append(joint)
    plan.goal_constraints = [constraints]
    reply = call(plan_client, request, 40).motion_plan_response
    row = {'trial': trial_id, 'error_code': reply.error_code.val,
           'planning_time_s': reply.planning_time,
           'start_q': {name: start['joints'][name] for name in joint_names},
           'goal_q': {name: goal['joints'][name] for name in joint_names}}
    trajectory = reply.trajectory.joint_trajectory
    row['trajectory_points'] = len(trajectory.points)
    row['trajectory_joint_names'] = list(trajectory.joint_names)
    if trajectory.points:
        final = trajectory.points[-1].time_from_start
        row['trajectory_duration_s'] = final.sec + final.nanosec / 1e9
    invalid = []
    for index, point in enumerate(trajectory.points):
        state = GetStateValidity.Request()
        state.group_name = 'alpha5'
        state.robot_state.is_diff = True
        state.robot_state.joint_state.name = list(trajectory.joint_names)
        state.robot_state.joint_state.position = list(point.positions)
        verdict = call(validity_client, state, 10)
        if not verdict.valid:
            invalid.append({'point': index, 'contacts': sorted({
                (c.contact_body_1, c.contact_body_2) for c in verdict.contacts})})
    row['invalid_waypoints'] = invalid
    results.append(row)
    print('trial', trial_id, 'MoveIt code', row['error_code'],
          'points', row['trajectory_points'], 'invalid', len(invalid), flush=True)

summary = {
    'scope': 'new joint-space plans between archived pregrasp/grasp feedback in detached-object standalone MoveIt scene; no Gazebo execution or world target',
    'results': results,
}
args.output.write_text(json.dumps(summary, indent=2) + '\n')
node.destroy_node()
rclpy.shutdown()
