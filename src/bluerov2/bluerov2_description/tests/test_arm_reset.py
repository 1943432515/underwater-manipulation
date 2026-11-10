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

import ast
from unittest.mock import Mock

reset = Path(__file__).resolve().parents[1] / 'scripts/reset_pick_place_trial.py'
call = next(node for node in ast.parse(reset.read_text()).body
            if isinstance(node, ast.FunctionDef) and node.name == 'call')
context = {'n': Mock(), 'rclpy': Mock()}
exec(compile(ast.Module(body=[call], type_ignores=[]), str(reset), 'exec'), context)
first = Mock()
first.done.return_value = False
second = Mock()
second.done.return_value = True
scene = object()
second.result.return_value = scene
client = Mock()
client.call_async.side_effect = [first, second]
assert context['call'](client, object(), attempts=3, response_timeout=4) is scene
assert client.call_async.call_count == 2
first.cancel.assert_called_once()
client.call_async.reset_mock()
client.call_async.side_effect = [first]
try:
    context['call'](client, object())
except RuntimeError as error:
    assert str(error) == 'Service response missing'
    client.call_async.assert_called_once()
else:
    raise AssertionError('A service without a response was treated as successful')
print('PASS: reset scene reads can retry while default mutating calls are single-shot')
