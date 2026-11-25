"""Compare terminal integrated trials while keeping different profiles separate."""
import argparse
import json
from pathlib import Path
import re

from assess_integrated_trial import assess


def camera_image_matches(root, trial_dir):
    """Pair images retained by the approach recorder with source-stamped estimates."""
    paths = (root / 'vehicle_hold_trace.jsonl', trial_dir / 'approach/trace.jsonl',
             trial_dir / 'camera_accuracy.jsonl')
    if not all(path.exists() for path in paths):
        return None
    bounds = {}
    for line in paths[0].read_text().splitlines():
        row = json.loads(line)
        phase = row['phase_at_receipt']
        stamp = row['receipt_sim_ns']
        if phase in ('approach_started', 'visual_lock_acquired'):
            bounds.setdefault(phase, [stamp, stamp])[1] = stamp
    images = set()
    for line in paths[1].read_text().splitlines():
        row = json.loads(line)
        if row['kind'] == 'image':
            images.add(row['source_stamp_ns'])
    detections = {json.loads(line)['capture_sim_ns'] for line in paths[2].read_text().splitlines()}
    result = {}
    for phase, (start, end) in bounds.items():
        # Exclude one truth sample interval at each receipt-time boundary.
        sampled = {ns for ns in images if start + 100_000_000 <= ns <= end - 100_000_000}
        result[phase] = {'recorded_images': len(sampled), 'truth_matched_detections': len(sampled & detections)}
    return result


def summarize(roots):
    profiles = {}
    for root in roots:
        outcome = assess(root)
        config = json.loads((root / 'configuration.json').read_text())
        trial_dir = root / config.get('manipulation_dir', 'physical_trial18')
        transit = json.loads((root / 'transit.json').read_text())
        run_path = trial_dir / 'run.json'
        run = json.loads(run_path.read_text()) if run_path.exists() else {}
        if outcome['manipulation_status'] not in ('workflow_completed', 'failed') and not (
                not run and transit['status'] == 'failed'):
            raise ValueError(f'Integrated trial is not terminal: {root}')
        parameters = dict(run['parameters']) if run else None
        if parameters is not None:
            parameters['grasp_correction_gain'] = float(parameters.get('grasp_correction_gain', .5))
        profile = {'controller_sha256': run.get('mission_script_sha256'), 'reset_sha256': run.get('reset_script_sha256'),
                   'transit_verifier_sha256': config.get('transit_verifier_sha256'),
                   'camera_observer_sha256': run.get('camera_observer_sha256'),
                   'water_current_world_mps': config.get('water_current_world_mps', [0.0, 0.0, 0.0]),
                   'water_current_profile': config.get('water_current_profile', 'constant'),
                   'water_current_amplitude_world_mps': config.get('water_current_amplitude_world_mps', [0.0, 0.0, 0.0]),
                   'water_current_frequency_hz': config.get('water_current_frequency_hz', 0.1),
                   'water_current_phase_rad': config.get('water_current_phase_rad', 0.0),
                   'current_publisher_sha256': config.get('current_publisher_sha256'),
                   'parameters': parameters,
                   'world_arguments': config['commands']['world'], 'camera_tilt_rad': config.get('camera_tilt_rad', 0.0)}
        key = json.dumps(profile, sort_keys=True)
        group = profiles.setdefault(key, {'configuration': profile, 'trials': []})
        log_path = trial_dir / 'mission.txt'
        log = log_path.read_text() if log_path.exists() else ''
        moveit_path = root / 'moveit.log'
        moveit_log = moveit_path.read_text(errors='replace') if moveit_path.exists() else ''
        terminal = re.search(r'Pick-and-place mission stopped: (.*)', log)
        phases = set(re.findall(r'Physical phase: (\w+)', log))
        log_events = re.findall(r'MoveIt error (-?[0-9]+); retrying|failed with MoveIt error code (-?[0-9]+)', log)
        pregrasp_rejections = re.findall(r'Pregrasp candidate rejected at ([0-9.]+) m extra standoff: (.*)', log)
        group['trials'].append({
            'trial': root.name, 'target_world_xyz': outcome['target_world_xyz'], 'stage': run.get('phase', 'transit'),
            'transit_pass': outcome['transit_pass'], 'worksite_hold_pass': outcome['worksite_hold_pass'],
            'camera_and_lock_observed': outcome['camera_and_lock_observed'],
            'grasp_confirmed': 'contacts_confirmed' in phases, 'transport_completed': 'transport_complete' in phases,
            'integrated_pass': outcome['integrated_pass'], 'release_accuracy_pass': outcome['release_accuracy_pass'],
            'release_max_error_m': outcome['release'].get('max_error_m'),
            'release_two_seconds_error_m': outcome['release'].get('error_at_two_seconds_m'),
            'mission_wall_s': run.get('mission_wall_s'),
            'transit_legs_wall_s': {leg['label']: leg['elapsed_wall_s'] for leg in transit['legs']},
            'hold': outcome['hold'],
            'camera_by_phase': outcome['camera'].get('by_phase'),
            'camera_retained_image_matches_by_phase': camera_image_matches(root, trial_dir),
            'moveit_error_codes': [int(retry or terminal_code) for retry, terminal_code in log_events],
            'pregrasp_candidate_rejections': [{'extra_standoff_m': float(standoff), 'reason': reason}
                                              for standoff, reason in pregrasp_rejections],
            'moveit_path_validation_rejections': moveit_log.count("PlanningResponseAdapter 'ValidateSolution' failed"),
            'moveit_logged_collision_pairs': sorted(set(re.findall(
                r"Found a contact between '([^']+)' .* and '([^']+)' .* constitutes a collision", moveit_log))),
            'unexpected_approach_target_contact': 'Unexpected target contact during open-gripper approach' in log,
            'failure': terminal[1] if terminal else run.get('failure', transit.get('error')),
        })

    for group in profiles.values():
        rows = group['trials']
        group['attempts'] = len(rows)
        group['integrated_passes'] = sum(row['integrated_pass'] for row in rows)
        group['grasp_confirmations'] = sum(row['grasp_confirmed'] for row in rows)
    return {'attempts': sum(group['attempts'] for group in profiles.values()),
            'integrated_passes': sum(group['integrated_passes'] for group in profiles.values()),
            'profiles': list(profiles.values()),
            'note': 'Launch arguments, controller and evaluation versions define groups. Counts describe these runs only. '
                    'Transit failures without a manipulation manifest are counted in a separate unverified profile. '
                    'Image matches refer to the retained image subset and require transformable truth. '
                    'Contact and MoveIt fields describe recorded events, with limited coverage of collisions and planning attempts.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    args = parser.parse_args()
    if len(set(path.resolve() for path in args.runs)) != len(args.runs):
        parser.error('Each run must appear once')
    print(json.dumps(summarize(args.runs), indent=2))
