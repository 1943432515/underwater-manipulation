"""Summarize matched, terminal camera-driven physical trials for thesis evaluation."""
import argparse
import json
from pathlib import Path
import re

from evaluate_release_accuracy import evaluate


def load_trial(root):
    run = json.loads((root / 'run.json').read_text())
    if run['status'] not in ('workflow_completed', 'failed'):
        raise ValueError(f'Trial is not terminal: {root}')
    accuracy_file = root / 'release_accuracy.json'
    accuracy = (json.loads(accuracy_file.read_text()) if accuracy_file.exists()
                else evaluate(root, .006))
    log_path = root / 'mission.txt'
    log = log_path.read_text() if log_path.exists() else ''
    phases = re.findall(r'Physical phase: (\w+)', log)
    camera_file = root / 'camera_accuracy_by_phase.json'
    camera = json.loads(camera_file.read_text()) if camera_file.exists() else None
    if camera is None and (root / 'camera_accuracy.json').exists():
        camera = json.loads((root / 'camera_accuracy.json').read_text()).get('by_phase')
    planning_events = re.findall(r'MoveIt error (-?[0-9]+); retrying|failed with MoveIt error code (-?[0-9]+)', log)
    return run, {
        'trial': root.name, 'target_world_xyz': run['target_world_xyz'], 'workflow_status': run['status'],
        'bilateral_grasp_confirmed': 'contacts_confirmed' in phases,
        'release_acknowledged': 'released' in phases,
        'release_accuracy_pass': accuracy['release_accuracy_pass'],
        'placement_max_error_mm': accuracy['max_error_m'] * 1000 if 'max_error_m' in accuracy else None,
        'placement_error_at_two_seconds_mm': (accuracy['error_at_two_seconds_m'] * 1000
                                              if accuracy.get('error_at_two_seconds_m') is not None else None),
        'mission_wall_s': run.get('mission_wall_s'),
        'logged_moveit_failure_codes': [int(retry or terminal) for retry, terminal in planning_events],
        'logged_ik_failures': len(re.findall(r'No collision-free IK solution|Placement IK failed', log)),
        'unexpected_target_contact_reported': 'Unexpected target contact during open-gripper approach' in log,
        'camera_error_by_receipt_phase': camera,
        'terminal_error': next((line.split('mission stopped: ', 1)[1] for line in log.splitlines()
                                if 'mission stopped: ' in line), run.get('failure')),
    }


def summarize(roots):
    runs, rows = zip(*(load_trial(root) for root in roots))
    frozen = ('revision', 'mission_script_sha256', 'parameters')
    for key in frozen:
        if runs[0].get(key) is None or any(run.get(key) != runs[0][key] for run in runs):
            raise ValueError(f'Trials do not share {key}')
    return {**{key: runs[0][key] for key in frozen}, 'trials': rows, 'attempted': len(rows),
            'grasp_confirmed': sum(row['bilateral_grasp_confirmed'] for row in rows),
            'workflow_completed': sum(row['workflow_status'] == 'workflow_completed' for row in rows),
            'release_accuracy_pass': sum(row['release_accuracy_pass'] for row in rows),
            'note': ('Planning failures are observed MoveIt/IK log events, not OMPL internal attempts. '
                     'The approach collision guard monitors robot-to-target contact only. '
                     'The camera statistics reflect visible detections, with no inference about missing frames.')}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trials', type=Path, nargs='+')
    args = parser.parse_args()
    if len(set(path.resolve() for path in args.trials)) != len(args.trials):
        parser.error('Each trial must appear once')
    print(json.dumps(summarize(args.trials), indent=2))
