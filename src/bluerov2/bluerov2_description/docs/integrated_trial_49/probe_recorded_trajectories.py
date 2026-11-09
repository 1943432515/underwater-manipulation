"""Replay trial 49 planned waypoints against their captured MoveIt scenes."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import time

import rclpy
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
from rosidl_runtime_py.set_message import set_message_fields


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--docs-root', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
args.docs_root = args.docs_root.resolve()

trial_root = args.docs_root / 'integrated_trial_49'
source = trial_root / 'manipulation/motion_trajectories.jsonl'
manifest = json.loads((trial_root / 'manipulation/motion_evidence_manifest.json').read_text())
model_roots = {'bluerov2_description': args.docs_root.parent,
               'reach_description': args.docs_root.parent.parents[1] / 'reach_ros2/reach_description'}
for named_file, expected_hash in manifest['provenance']['source_file_sha256'].items():
    package_name, relative = named_file.split('/', 1)
    actual_hash = hashlib.sha256((model_roots[package_name] / relative).read_bytes()).hexdigest()
    if actual_hash != expected_hash:
        raise RuntimeError(f'Model file changed since trial 49: {named_file}')
rows = [json.loads(line) for line in source.read_text().splitlines()]
requests = [row for row in rows if row['event'] == 'move_group_request']
results = [row for row in rows if row['event'] == 'move_group_result']
if len(requests) != len(results):
    raise RuntimeError('Request/result count mismatch')
for request, result in zip(requests, results):
    if (request['label'], request['attempt']) != (result['label'], result['attempt']):
        raise RuntimeError('Request/result order mismatch')

rclpy.init()
node = rclpy.create_node('trial49_recorded_trajectory_probe')
scene_client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
validity_client = node.create_client(GetStateValidity, '/check_state_validity')
reader = node.create_client(GetPlanningScene, '/get_planning_scene')
for client, name in ((scene_client, 'apply_planning_scene'),
                     (validity_client, 'check_state_validity'),
                     (reader, 'get_planning_scene')):
    if not client.wait_for_service(timeout_sec=20):
        raise SystemExit(f'MoveIt /{name} unavailable')


def call(client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    if not future.done() or future.result() is None:
        raise RuntimeError('MoveIt service call failed or timed out')
    return future.result()


def query(joint_names, positions):
    request = GetStateValidity.Request()
    request.group_name = 'alpha5'
    request.robot_state.is_diff = True
    request.robot_state.joint_state.name = joint_names
    request.robot_state.joint_state.position = positions
    response = call(validity_client, request)
    return {'valid': bool(response.valid),
            'contacts': sorted({(item.contact_body_1, item.contact_body_2)
                                for item in response.contacts})}


evidence = []
for request, result in zip(requests, results):
    if result['result']['error_code']['val'] != 1:
        continue
    scene = PlanningScene()
    scene_data = copy.deepcopy(request['scene'])
    # rosidl_runtime_py serializes CollisionObject.operation (octet) as one
    # JSON character; restore bytes before set_message_fields.
    for item in scene_data['world']['collision_objects']:
        item['operation'] = item['operation'].encode('latin1')
    for item in scene_data['robot_state']['attached_collision_objects']:
        item['object']['operation'] = item['object']['operation'].encode('latin1')
    set_message_fields(scene, scene_data)
    scene.is_diff = False
    # ApplyPlanningScene does not clear old world objects when given a full
    # scene. Remove objects absent from this captured scene explicitly.
    read_request = GetPlanningScene.Request()
    read_request.components.components = 255
    old_scene = call(reader, read_request).scene
    expected_ids = {obj.id for obj in scene.world.collision_objects}
    stale_ids = {obj.id for obj in old_scene.world.collision_objects} - expected_ids
    if stale_ids:
        removal = PlanningScene()
        removal.is_diff = True
        removal.world.collision_objects = [
            CollisionObject(id=object_id, operation=CollisionObject.REMOVE)
            for object_id in sorted(stale_ids)]
        if not call(scene_client, ApplyPlanningScene.Request(scene=removal)).success:
            raise RuntimeError(f'Could not remove stale world objects: {stale_ids}')
    applied = call(scene_client, ApplyPlanningScene.Request(scene=scene))
    if not applied.success:
        raise RuntimeError(f'Could not restore scene for {result["label"]}')
    read_request = GetPlanningScene.Request()
    read_request.components.components = 255
    expected_world = sorted(obj.id for obj in scene.world.collision_objects)
    expected_attached = sorted(obj.object.id for obj in scene.robot_state.attached_collision_objects)
    deadline = time.monotonic() + 5
    while True:
        live = call(reader, read_request).scene
        actual_world = sorted(obj.id for obj in live.world.collision_objects)
        actual_attached = sorted(obj.object.id for obj in live.robot_state.attached_collision_objects)
        if expected_world == actual_world and expected_attached == actual_attached:
            break
        if time.monotonic() >= deadline:
            raise RuntimeError(f'Restored scene mismatch at {result["label"]}: world {actual_world} vs {expected_world}; attached {actual_attached} vs {expected_attached}')
        time.sleep(0.05)
    trajectory = result['result']['planned_trajectory']['joint_trajectory']
    names = trajectory['joint_names']
    points = trajectory['points']
    attached = scene.robot_state.attached_collision_objects
    invalid = []
    for index, point in enumerate(points):
        check = query(names, point['positions'])
        if not check['valid']:
            invalid.append({'type': 'waypoint', 'index': index, **check})
    for index, (before, after) in enumerate(zip(points, points[1:])):
        midpoint = [(a + b) / 2 for a, b in zip(before['positions'], after['positions'])]
        check = query(names, midpoint)
        if not check['valid']:
            invalid.append({'type': 'joint_midpoint', 'index': index, **check})
    entry = {'label': result['label'], 'attempt': result['attempt'],
             'scene_world_objects': [obj.id for obj in scene.world.collision_objects],
             'scene_attached_objects': [obj.object.id for obj in attached],
             'waypoints': len(points), 'joint_midpoints': max(len(points) - 1, 0),
             'invalid': invalid}
    evidence.append(entry)
    print(entry['label'], 'waypoints', entry['waypoints'],
          'midpoints', entry['joint_midpoints'], 'invalid', len(invalid), flush=True)

if not any(item['label'] == 'place' and 'carry_sphere_test' in item['scene_attached_objects']
           for item in evidence):
    raise RuntimeError('No carrying placement path checked')
summary = {'scope': 'trial 49 saved successful planned joint waypoints and adjacent joint-space midpoints, with each recorded full planning scene in standalone MoveIt; not a continuous-path or Gazebo contact proof',
           'source': str(source), 'successful_plans': len(evidence),
           'waypoint_queries': sum(item['waypoints'] for item in evidence),
           'midpoint_queries': sum(item['joint_midpoints'] for item in evidence),
           'invalid_queries': sum(len(item['invalid']) for item in evidence),
           'plans': evidence}
args.output.write_text(json.dumps(summary, indent=2) + '\n')
node.destroy_node()
rclpy.shutdown()
if summary['invalid_queries']:
    raise SystemExit(f'{summary["invalid_queries"]} sampled trajectory states are invalid')
