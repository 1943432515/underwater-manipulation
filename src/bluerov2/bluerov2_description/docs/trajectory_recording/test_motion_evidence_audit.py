"""Verify that the wrapper rejects missing placement attachment evidence."""
import json
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).parent))
from run_physical_with_trajectory_evidence import audit  # noqa: E402

rows = [
    {'event': 'move_group_request', 'label': 'place', 'attempt': 1,
     'scene': {'robot_state': {'attached_collision_objects': [
         {'object': {'id': 'carry_sphere_test'}}]}}},
    {'event': 'move_group_result', 'label': 'place', 'attempt': 1,
     'result': {'error_code': {'val': 1},
                'planned_trajectory': {'joint_trajectory': {'points': [{'positions': [1.0]}]}}}},
    {'event': 'execute_trajectory_request', 'label': 'grasp', 'attempt': 1},
    {'event': 'execute_trajectory_result', 'label': 'grasp', 'attempt': 1},
]
with tempfile.TemporaryDirectory(prefix='trajectory-audit-') as temporary:
    path = Path(temporary) / 'motion.jsonl'
    path.write_text(''.join(json.dumps(row) + '\n' for row in rows))
    assert audit(path)['attached_placement_scene_recorded']
    rows[0]['scene']['robot_state']['attached_collision_objects'] = []
    path.write_text(''.join(json.dumps(row) + '\n' for row in rows))
    try:
        audit(path)
    except RuntimeError as error:
        assert 'attached target' in str(error)
    else:
        raise AssertionError('Missing attachment evidence was accepted')
print('PASS: trajectory evidence audit accepts complete data and rejects missing attachment')
