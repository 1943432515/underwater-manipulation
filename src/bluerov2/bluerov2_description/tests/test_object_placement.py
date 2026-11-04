import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock
from moveit_msgs.msg import AttachedCollisionObject, PlanningScene
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive

spec = importlib.util.spec_from_file_location('mission', Path(__file__).resolve().parents[1] / 'scripts/autonomous_pick_place.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
scene = PlanningScene()
a = AttachedCollisionObject()
a.link_name = 'gripper'
a.object.id = 'target'
a.object.header.frame_id = 'gripper'
primitive = SolidPrimitive()
primitive.type = SolidPrimitive.SPHERE
primitive.dimensions = [.015]
a.object.primitives = [primitive]
p = Pose()
p.position.z = .21
a.object.primitive_poses = [p]
scene.robot_state.attached_collision_objects = [a]
node = NS(planning_scene=lambda: scene, target_id='target', get_logger=lambda: Mock(),
          rotate_vector_xyzw=m.AutonomousPickPlace.rotate_vector_xyzw,
          planning_frame='base', position_tolerance=.006)
link, offset = m.AutonomousPickPlace.attached_center_offset(node)
assert link == 'gripper' and offset == (0., 0., .21)
c = m.AutonomousPickPlace.make_constraints(node, link, (.55, .20, -.12), point_offset=offset)
pc = c.position_constraints[0]
assert pc.target_point_offset.z == .21
assert pc.constraint_region.primitive_poses[0].position.x == .55
assert not c.orientation_constraints
# CollisionObject pose must be composed with the primitive center, not ignored.
a = scene.robot_state.attached_collision_objects[0]
a.object.pose.position.x = .1
a.object.pose.orientation.z = math.sqrt(.5)
a.object.pose.orientation.w = math.sqrt(.5)
a.object.primitive_poses[0].position.x = .1
link, offset = m.AutonomousPickPlace.attached_center_offset(node)
assert all(abs(x-y)<1e-9 for x,y in zip(offset,(.1,.1,.21))), offset
scene.robot_state.attached_collision_objects = []
try:
    m.AutonomousPickPlace.attached_center_offset(node)
except RuntimeError:
    pass
else:
    raise AssertionError('Missing attached target accepted')
print('PASS: object center offset, composed poses, position goal, and missing-target rejection')
