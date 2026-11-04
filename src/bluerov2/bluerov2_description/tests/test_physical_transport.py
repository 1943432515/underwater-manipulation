import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock
root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'scripts'))
spec=importlib.util.spec_from_file_location('mission',root/'scripts/autonomous_pick_place.py')
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
node=NS(transport_mode='physical_contact',grasp_command_pub=Mock())
for command in ['attach','detach']:
    try:m.AutonomousPickPlace.send_grasp_command(node,command)
    except RuntimeError as exc:assert 'forbidden' in str(exc)
    else:raise AssertionError('Physical mode issued Gazebo command')
node.grasp_command_pub.publish.assert_not_called()
node=NS(contact_fault=None,active_motion_handle=Mock(),get_logger=lambda:Mock(),
        monitor_physical_contact=True,contact_confirmation=Mock(),
        get_clock=lambda:NS(now=lambda:NS(nanoseconds=100)))
node.contact_confirmation.confirmed.return_value=False
node.fail_physical_contact=lambda reason:m.AutonomousPickPlace.fail_physical_contact(node,reason)
m.AutonomousPickPlace.check_physical_contact(node)
assert 'lost' in node.contact_fault
node.active_motion_handle.cancel_goal_async.assert_called_once()
m.AutonomousPickPlace.check_physical_contact(node)
node.active_motion_handle.cancel_goal_async.assert_called_once()
node.check_physical_contact=lambda:m.AutonomousPickPlace.check_physical_contact(node)
try:m.AutonomousPickPlace.require_physical_contact(node)
except RuntimeError:pass
else:raise AssertionError('Contact failure not propagated')

from geometry_msgs.msg import Transform
tf=Transform();tf.rotation.w=1.;tf.translation.x=1.
node=NS(parent_link='bluerov2/alpha5_m1_link',target_id='carry_sphere_test',tcp_link='bluerov2/alpha5_tcp',
        payload_offset=(0.,0.,.185),require_physical_contact=Mock(),
        apply_scene_client=Mock(),spin_future=Mock(return_value=NS(success=True)),wait_for_scene_attachment=Mock(),
        tf_buffer=NS(lookup_transform=Mock(return_value=NS(transform=tf))),
        rotate_vector_xyzw=m.AutonomousPickPlace.rotate_vector_xyzw,
        grasp_command_pub=Mock())
node.payload_touch_links=lambda:[node.parent_link,"bluerov2/alpha5_rs1_124_link","bluerov2/alpha5_rs1_130_link","bluerov2/alpha5_rs1_139_link",node.tcp_link]
from moveit_msgs.msg import AllowedCollisionMatrix
node.touch_collision_matrix=Mock(return_value=AllowedCollisionMatrix())
node.apply_scene_client.wait_for_service.return_value=True
m.AutonomousPickPlace.apply_payload_scene(node,True)
scene=node.apply_scene_client.call_async.call_args.args[0].scene
obj=scene.robot_state.attached_collision_objects[0]
assert obj.link_name==node.parent_link and len(obj.touch_links)==5
assert obj.object.primitive_poses[0].position.z==.185
assert not scene.world.collision_objects
node.grasp_command_pub.publish.assert_not_called()
m.AutonomousPickPlace.apply_payload_scene(node,False)
scene=node.apply_scene_client.call_async.call_args.args[0].scene
assert scene.robot_state.attached_collision_objects[0].object.operation==m.CollisionObject.REMOVE
assert scene.world.collision_objects[0].header.frame_id=='world'
assert scene.world.collision_objects[0].primitive_poses[0].position.x==1.
node.grasp_command_pub.publish.assert_not_called()
print('PASS: physical mode forbids Gazebo attach/detach; contact loss cancels and propagates; payload bookkeeping changes only MoveIt scene')
