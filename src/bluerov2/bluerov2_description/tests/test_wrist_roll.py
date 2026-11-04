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
assert len(req.constraints.joint_constraints)==1
c=req.constraints.joint_constraints[0]
assert c.joint_name=='bluerov2/alpha5_axis_b' and c.position==node.ik_wrist_roll_seed
assert c.tolerance_above==.01 and c.tolerance_below==.01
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
print('PASS: wrist seed and constraint, disabled mode, missing-joint rejection')
