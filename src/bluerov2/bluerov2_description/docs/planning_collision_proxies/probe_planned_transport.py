"""Replan archived carrying joint goals with the measured attached sphere."""
import argparse
import json
from pathlib import Path
import re
from zipfile import ZipFile

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, Constraints, JointConstraint, RobotState
from moveit_msgs.srv import GetMotionPlan, GetStateValidity
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--docs-root', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()

joint_names = [f'bluerov2/alpha5_axis_{axis}' for axis in 'edcb']
parent = 'bluerov2/alpha5_m1_link'
touch_links = [parent, 'bluerov2/alpha5_rs1_124_link',
               'bluerov2/alpha5_rs1_130_link', 'bluerov2/alpha5_rs1_139_link',
               'bluerov2/alpha5_tcp']
pattern = re.compile(r'Contact sphere center in bluerov2/alpha5_m1_link: \(([^)]+)\)')


def attached_sphere(offset):
    attached = AttachedCollisionObject()
    attached.link_name = parent
    attached.touch_links = touch_links
    attached.object = CollisionObject()
    attached.object.header.frame_id = parent
    attached.object.id = 'carry_sphere_test'
    attached.object.operation = CollisionObject.ADD
    attached.object.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.015])]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = offset
    pose.orientation.w = 1.0
    attached.object.primitive_poses = [pose]
    return attached


records = []
for trial_id in (46, 47, 48):
    root = args.docs_root / f'integrated_trial_{trial_id}'
    match = pattern.search((root / 'manipulation/mission.txt').read_text())
    if match is None:
        raise RuntimeError(f'No measured payload offset in trial {trial_id}')
    offset = [float(v) for v in match.group(1).split(',')]
    first = last = None
    with ZipFile(root / 'raw_records.zip') as archive:
        with archive.open('manipulation/contacts/trace.jsonl') as trace:
            for line in trace:
                row = json.loads(line)
                if row.get('kind') == 'target' and row.get('phase') == 'payload_scene_added':
                    first = first or row
                    last = row
    if first is None or last is None:
        raise RuntimeError(f'No carrying feedback: trial {trial_id}')
    records.append((trial_id, first, last, offset))

rclpy.init()
node = rclpy.create_node('offline_transport_plan_probe')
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
for trial_id, start, goal, offset in records:
    sphere = attached_sphere(offset)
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
    plan.start_state.attached_collision_objects = [sphere]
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
    included = [entry.object.id for entry in reply.trajectory_start.attached_collision_objects]
    trajectory = reply.trajectory.joint_trajectory
    row = {'trial': trial_id, 'error_code': reply.error_code.val,
           'planning_time_s': reply.planning_time,
           'payload_offset_m': offset, 'trajectory_start_attached_ids': included,
           'trajectory_points': len(trajectory.points),
           'trajectory_joint_names': list(trajectory.joint_names),
           'start_q': {name: start['joints'][name] for name in joint_names},
           'goal_q': {name: goal['joints'][name] for name in joint_names}}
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
        state.robot_state.attached_collision_objects = [sphere]
        verdict = call(validity_client, state, 10)
        if not verdict.valid:
            invalid.append({'point': index, 'contacts': sorted({
                (c.contact_body_1, c.contact_body_2) for c in verdict.contacts})})
    row['invalid_waypoints'] = invalid
    results.append(row)
    print('trial', trial_id, 'MoveIt code', row['error_code'],
          'start attached', included, 'points', row['trajectory_points'],
          'invalid', len(invalid), flush=True)

args.output.write_text(json.dumps({
    'scope': 'new joint-space carrying plans between archived first/last feedback with measured initial attached sphere in standalone MoveIt scene; no Gazebo execution or world target',
    'results': results,
}, indent=2) + '\n')
node.destroy_node()
rclpy.shutdown()
