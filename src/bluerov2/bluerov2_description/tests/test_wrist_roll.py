from pathlib import Path
import importlib.util
from types import SimpleNamespace as NS
from moveit_msgs.srv import GetPositionIK
spec=importlib.util.spec_from_file_location('mission',Path(__file__).resolve().parents[1]/'scripts/autonomous_pick_place.py')
m=importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
node=NS(ik_wrist_roll_seed=1.57079632679,ik_joint_tolerance=.01)
req=GetPositionIK.Request().ik_request
req.robot_state.joint_state.name=['other','bluerov2/alpha5_axis_b']
req.robot_state.joint_state.position=[.5,3.]
m.AutonomousPickPlace.apply_wrist_roll_seed(node,req)
assert req.robot_state.joint_state.position[0]==.5
assert req.robot_state.joint_state.position[1]==node.ik_wrist_roll_seed
assert not req.constraints.joint_constraints
node.ik_wrist_roll_seed=-1.
req=GetPositionIK.Request().ik_request
m.AutonomousPickPlace.apply_wrist_roll_seed(node,req)
assert not req.constraints.joint_constraints
node.ik_wrist_roll_seed=1.
try:
    m.AutonomousPickPlace.apply_wrist_roll_seed(node,req)
except RuntimeError:
    pass
else:
    raise AssertionError('Missing roll joint accepted')
# Reject an IK success whose FK does not match the requested link position.
from unittest.mock import Mock
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import RobotState
state=RobotState()
state.joint_state.name=['bluerov2/alpha5_axis_b']
state.joint_state.position=[0.]
pose=PoseStamped()
pose.pose.position.x=.21
node.planning_frame='base'
node.position_tolerance=.006
node.fk_client=Mock()
node.validity_client=Mock()
node.spin_future=Mock(return_value=NS(error_code=NS(val=1),pose_stamped=[pose]))
try:
    m.AutonomousPickPlace.enforce_wrist_roll(node,state,'gripper',(0.,0.,0.))
except RuntimeError:
    pass
else:
    raise AssertionError('Inconsistent FK accepted')
node.validity_client.call_async.assert_not_called()
print('PASS: wrist seed, disabled mode, missing joint and inconsistent FK rejection')


from moveit_msgs.msg import MotionPlanRequest
from types import SimpleNamespace

for mode, seed, label, expected in [
    ("physical_contact", 0.0, "grasp", 1),
    ("physical_contact", 1.57, "place_contact_correction", 1),
    ("physical_contact", 1.57, "pregrasp", 0),
    ("physical_contact", -1.0, "place", 0),
    ("logical_attach", 1.57, "place", 0),
]:
    request = MotionPlanRequest()
    node = SimpleNamespace(transport_mode=mode, ik_wrist_roll_seed=seed)
    m.AutonomousPickPlace.constrain_physical_wrist_path(node, request, label)
    constraints = request.path_constraints.joint_constraints
    assert len(constraints) == expected
    if expected:
        assert constraints[0].joint_name == "bluerov2/alpha5_axis_b"
        assert constraints[0].position == seed
        assert constraints[0].tolerance_below == constraints[0].tolerance_above == 0.04
print("PASS: physical wrist roll stays bounded after pregrasp; unspecified and logical paths unchanged")

from moveit_msgs.msg import ContactInformation

node = NS(ik_wrist_roll_seed=0., ik_joint_tolerance=.01, planning_frame='base', position_tolerance=.003,
          fk_client=Mock(), validity_client=Mock())
pose.pose.position.x = 0.
node.spin_future = Mock(side_effect=[NS(error_code=NS(val=1), pose_stamped=[pose]),
                                    NS(valid=False, contacts=[ContactInformation(contact_body_1='jaw',
                                                                               contact_body_2='target')])])
try:
    m.AutonomousPickPlace.enforce_wrist_roll(node, state, 'gripper', (0., 0., 0.))
except m.InvalidWristGoal as exc:
    assert 'jaw / target' in str(exc)
else:
    raise AssertionError('Invalid wrist goal was accepted')

node = NS(transport_mode='physical_contact', grasp_offset=[0., 0., .185], grasp_correction_gain=.75,
          grasp_center_link='contact_center', get_logger=lambda: Mock(), validate_alignment_correction=Mock(),
          rotate_vector_xyzw=m.AutonomousPickPlace.rotate_vector_xyzw,
          move_to=Mock(side_effect=[m.InvalidWristGoal('jaw / target'), None]))
m.AutonomousPickPlace.move_grasp_alignment(node, 1, [.004, 0., .185], [0., 0., 0., 1.], [0., 0., 0.], .004)
assert [call.args[2][0] for call in node.move_to.call_args_list] == [.003, .0015]
node.move_to.reset_mock()
node.move_to.side_effect = RuntimeError('execution failed')
try:
    m.AutonomousPickPlace.move_grasp_alignment(node, 1, [.004, 0., .185], [0., 0., 0., 1.], [0., 0., 0.], .004)
except RuntimeError:
    node.move_to.assert_called_once()
else:
    raise AssertionError('Execution failure incorrectly retried')
print('PASS: fixed-roll collision details and bounded pre-execution alignment backoff')
