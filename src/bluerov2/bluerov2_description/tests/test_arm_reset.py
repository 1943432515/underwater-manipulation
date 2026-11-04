from pathlib import Path
import importlib.util
from types import SimpleNamespace as NS
from rclpy.parameter import Parameter
spec=importlib.util.spec_from_file_location('hold',Path(__file__).resolve().parents[1]/'scripts/pose_hold_publisher.py')
m=importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
target=[0.,3.,-1.57,.01]
node=NS(arm_positions=target[:],last_arm_goal=target[:])
result=m.PoseAndArmHold.on_parameters(node,[Parameter('arm_positions',value=target)])
assert result.successful and node.last_arm_goal is None
node.last_arm_goal=target[:]
result=m.PoseAndArmHold.on_parameters(node,[Parameter('arm_positions',value=[0.,float('nan'),0.,0.])])
assert not result.successful and node.last_arm_goal==target
print('PASS: identical explicit reset resends goal; invalid reset preserves prior goal')
