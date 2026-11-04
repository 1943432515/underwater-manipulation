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
