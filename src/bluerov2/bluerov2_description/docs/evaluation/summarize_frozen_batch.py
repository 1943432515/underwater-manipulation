"""Audit one frozen, same-condition batch from terminal integrated trials."""
import argparse
import json
from pathlib import Path


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--manifest', type=Path, required=True)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('runs', nargs='+', type=Path)
args = parser.parse_args()
batch = json.loads(args.manifest.read_text())
assert [path.name for path in args.runs] == batch['planned_trials']
reference = None
domains = set()
partitions = set()
rows = []
for root in args.runs:
    assert json.loads((root / 'frozen_batch_manifest.json').read_text()) == batch, root
    assert (root / 'frozen_inputs_postrun_check.log').read_text().strip() == 'PASS: frozen executable inputs match', root
    config = json.loads((root / 'configuration.json').read_text())
    run = json.loads((root / 'manipulation/run.json').read_text())
    outcome = json.loads((root / 'analysis.json').read_text())
    assert run['status'] != 'running', root
    assert run['revision'] == batch['frozen']['repo_head'][:7], root
    assert run['mission_script_sha256'] == batch['frozen']['runtime_files_sha256']['scripts/autonomous_pick_place.py']
    assert run['reset_script_sha256'] == batch['frozen']['runtime_files_sha256']['scripts/reset_pick_place_trial.py']
    assert config['target_world_xyz'] == batch['condition']['target_world_xyz']
    for key in ('camera_tilt_rad', 'camera_noise_stddev', 'grasp_correction_gain', 'jaw_open_angle_rad'):
        assert config[key] == batch['condition'][key], (root, key)
    assert list(config['water_current_world_mps']) == batch['condition']['water_current_world_mps']
    profile = {'world_command': config['commands']['world'],
               'mission_sha256': run['mission_script_sha256'],
               'reset_sha256': run['reset_script_sha256'],
               'transit_verifier_sha256': config['transit_verifier_sha256'],
               'camera_observer_sha256': run['camera_observer_sha256'],
               'task_parameters': run['parameters']}
    if reference is None:
        reference = profile
    assert profile == reference, f'Frozen profile mismatch: {root}'
    assert config['ros_domain_id'] not in domains and config['gazebo_partition'] not in partitions
    domains.add(config['ros_domain_id'])
    partitions.add(config['gazebo_partition'])
    release = outcome.get('release', {})
    camera = outcome.get('camera', {})
    hold = outcome.get('hold', {})
    rows.append({'trial': root.name, 'revision': run['revision'], 'integrated_pass': outcome['integrated_pass'],
                 'transit_pass': outcome['transit_pass'], 'hold_pass': outcome['worksite_hold_pass'],
                 'camera_pass': outcome['camera_and_lock_observed'],
                 'release_pass': outcome['release_accuracy_pass'],
                 'mission_status': run['status'], 'mission_wall_s': run.get('mission_wall_s'),
                 'hold_max_position_error_m': hold.get('max_position_error_m'),
                 'camera_median_error_m': camera.get('median_error_m'),
                 'camera_max_error_m': camera.get('max_error_m'),
                 'release_two_seconds_error_m': release.get('error_at_two_seconds_m'),
                 'release_max_error_m': release.get('max_error_m'),
                 'transport_bilateral_samples': release.get('transport_bilateral_samples'),
                 'frozen_inputs_pre_and_post_verified': True})

result = {'condition': batch['condition'], 'frozen': batch['frozen'], 'runtime_profile': reference,
          'attempts': len(rows), 'passes': sum(row['integrated_pass'] for row in rows),
          'trials': rows,
          'interpretation': 'Observed proportion for these independent restarts under one frozen profile; '
                            'a small selected batch is not a population success-rate estimate.'}
args.output.write_text(json.dumps(result, indent=2) + '\n')
print(f"AUDITED: {result['passes']}/{result['attempts']} integrated passes under one frozen profile")
