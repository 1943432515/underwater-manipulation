"""Check full live MoveIt PlanningScene JSON conversion in headless ROS."""
import argparse
import json
from pathlib import Path

import rclpy
from moveit_msgs.srv import GetPlanningScene
from rosidl_runtime_py.convert import message_to_ordereddict

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--docs-root', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
rclpy.init()
node = rclpy.create_node('planning_scene_serialization_probe')
client = node.create_client(GetPlanningScene, '/get_planning_scene')
if not client.wait_for_service(timeout_sec=20):
    raise SystemExit('Planning scene service unavailable')
request = GetPlanningScene.Request()
request.components.components = 255
future = client.call_async(request)
rclpy.spin_until_future_complete(node, future, timeout_sec=10)
if not future.done() or future.result() is None:
    raise RuntimeError('Planning scene query failed')
scene = future.result().scene
encoded = json.dumps(message_to_ordereddict(scene), separators=(',', ':'), allow_nan=False)
summary = {'encoded_bytes': len(encoded.encode()),
           'world_object_ids': [obj.id for obj in scene.world.collision_objects],
           'attached_object_ids': [obj.object.id for obj in scene.robot_state.attached_collision_objects]}
args.output.write_text(json.dumps(summary, indent=2) + '\n')
print(summary)
node.destroy_node()
rclpy.shutdown()
