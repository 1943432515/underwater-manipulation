"""Run the archived physical evaluation with opt-in complete MoveIt evidence."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import subprocess
import sys


def audit(path):
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    counts = Counter(row['event'] for row in rows)
    labels = sorted({row['label'] for row in rows})
    successful_plans = [row for row in rows if row['event'] == 'move_group_result'
                        and row['result']['error_code']['val'] == 1]
    if not successful_plans:
        raise RuntimeError('No successful MoveGroup result in trajectory evidence')
    motion_plans = [row for row in successful_plans
                    if row['result']['planned_trajectory']['joint_trajectory']['points']]
    zero_motion_plans = len(successful_plans) - len(motion_plans)
    if not motion_plans:
        raise RuntimeError('No successful MoveGroup result with trajectory points')
    for required in ('move_group_request', 'move_group_result',
                     'execute_trajectory_request', 'execute_trajectory_result'):
        if not counts[required]:
            raise RuntimeError(f'Missing trajectory evidence event: {required}')
    paired = {}
    for request_event, result_event in (
        ('move_group_request', 'move_group_result'),
        ('execute_trajectory_request', 'execute_trajectory_result'),
    ):
        requests = [row for row in rows if row['event'] == request_event]
        results = [row for row in rows if row['event'] == result_event]
        if len(requests) != len(results) or any(
            (request['label'], request['attempt']) != (result['label'], result['attempt'])
            for request, result in zip(requests, results)
        ):
            raise RuntimeError(f'Unpaired motion records: {request_event} / {result_event}')
        paired[request_event] = list(zip(requests, results))
    if not any(row['label'].startswith('place') for row in motion_plans):
        raise RuntimeError('No successful placement plan with trajectory points')
    successful_executions = [row for row in rows
                             if row['event'] == 'execute_trajectory_result'
                             and row['result']['error_code']['val'] == 1]
    if not any(row['label'] == 'grasp' for row in successful_executions):
        raise RuntimeError('No successful grasp trajectory execution')
    moving_placements = [(request, result) for request, result
                         in paired['move_group_request']
                         if result['label'].startswith('place')
                         and result['result']['error_code']['val'] == 1
                         and result['result']['planned_trajectory']['joint_trajectory']['points']]
    if not any(any(item['object']['id'] == 'carry_sphere_test'
                   for item in request['scene']['robot_state']['attached_collision_objects'])
               for request, _ in moving_placements):
        raise RuntimeError('No attached target in a successful moving placement plan')
    return {'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
            'records': len(rows), 'event_counts': dict(counts),
            'labels': labels, 'successful_plans': len(successful_plans),
            'motion_plans': len(motion_plans), 'zero_motion_plans': zero_motion_plans,
            'successful_executions': len(successful_executions),
            'attached_placement_scene_recorded': True}


def capture_provenance(package, revision):
    """Reject a stale ROS overlay and record the model files used by this run."""
    def command(*parts):
        return subprocess.check_output(parts, text=True).strip()

    actual_revision = command('git', '-C', str(package), 'rev-parse', 'HEAD')
    if actual_revision != revision:
        raise RuntimeError(f'Requested revision {revision} differs from checkout {actual_revision}')
    dirty = command('git', '-C', str(package), 'status', '--porcelain', '--untracked-files=no')
    if dirty:
        raise RuntimeError('Tracked Git files have uncommitted changes; commit before formal evaluation')
    files = {
        'bluerov2_description': (
            'launch/world_launch.py', 'launch/moveit_planning_launch.py',
            'urdf/bluerov2.xacro', 'urdf/alpha5_controllers.yaml',
            'config/moveit/bluerov2.srdf', 'config/moveit/kinematics.yaml',
            'config/moveit/joint_limits.yaml', 'config/moveit/moveit_controllers.yaml'),
        'reach_description': (
            'description/alpha_5/standard_jaws/alpha_5.config.xacro',
            'description/alpha_5/urdf.xacro',
            'description/alpha_5/gz.xacro'),
    }
    sources = {'bluerov2_description': package,
               'reach_description': package.parents[1] / 'reach_ros2/reach_description'}
    evidence = {}
    for name, relative_paths in files.items():
        prefix = Path(command('ros2', 'pkg', 'prefix', name))
        share = prefix / 'share' / name
        source_root = sources[name]
        for relative in relative_paths:
            expected = (source_root / relative).resolve(strict=True)
            effective = (share / relative).resolve(strict=True)
            if expected != effective:
                raise RuntimeError(f'ROS overlay mismatch for {name}/{relative}: {effective}')
            evidence[f'{name}/{relative}'] = hashlib.sha256(expected.read_bytes()).hexdigest()
    return {'git_revision': actual_revision, 'clean_tracked_worktree': True,
            'package_prefixes': {name: command('ros2', 'pkg', 'prefix', name)
                                 for name in files}, 'source_file_sha256': evidence}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--revision', required=True)
    parser.add_argument('--target-world-xyz', type=float, nargs=3, required=True)
    parser.add_argument('--parameter', action='append', default=[])
    args = parser.parse_args()
    if any(item.split(':=', 1)[0] == 'trajectory_record_path' for item in args.parameter):
        parser.error('trajectory_record_path is controlled by this wrapper')
    try:
        provenance = capture_provenance(args.package.resolve(), args.revision)
    except (OSError, subprocess.CalledProcessError, RuntimeError) as error:
        parser.error(f'Physical evaluation preflight failed: {error}')
    out = args.output_dir.resolve()
    record = out / 'motion_trajectories.jsonl'
    runner = args.package / 'docs/integrated_trial_46/run_physical_evaluation.py'
    command = [sys.executable, str(runner), '--package', str(args.package),
               '--output-dir', str(out), '--revision', args.revision,
               '--target-world-xyz', *map(str, args.target_world_xyz),
               '--parameter', f'trajectory_record_path:={record}']
    for value in args.parameter:
        command.extend(['--parameter', value])
    code = subprocess.run(command).returncode
    manifest = {'evaluation_exit_code': code, 'trajectory_record_path': str(record),
                'runner_sha256': hashlib.sha256(runner.read_bytes()).hexdigest(),
                'provenance': provenance}
    try:
        if not record.is_file():
            raise RuntimeError('Mission trajectory file was not created')
        manifest['trajectory_evidence'] = audit(record)
    except Exception as error:
        manifest['trajectory_audit_error'] = str(error)
        code = code or 1
    if out.is_dir():
        (out / 'motion_evidence_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    print(json.dumps(manifest, indent=2), flush=True)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
