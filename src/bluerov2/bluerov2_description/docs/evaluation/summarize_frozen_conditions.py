"""Group archived integrated runs by task condition and recorded executable evidence."""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None


def summarize(archives):
    groups = defaultdict(list)
    for archive in archives:
        config = json.loads((archive / 'configuration.json').read_text())
        run = json.loads((archive / 'manipulation/run.json').read_text())
        outcome = json.loads((archive / 'analysis.json').read_text())
        assert run['status'] != 'running', archive
        condition = {
            'target_world_xyz': config['target_world_xyz'],
            'camera_noise_stddev': config.get('camera_noise_stddev', 0.0),
            'water_current_world_mps': config.get('water_current_world_mps', [0.0, 0.0, 0.0]),
            'camera_tilt_rad': config['camera_tilt_rad'],
            'grasp_correction_gain': config['grasp_correction_gain'],
            'jaw_open_angle_rad': config['jaw_open_angle_rad'],
        }
        executable = {
            'mission_sha256': run.get('mission_script_sha256'),
            'reset_sha256': run.get('reset_script_sha256'),
            'transit_verifier_sha256': config.get('transit_verifier_sha256'),
            'camera_observer_sha256': run.get('camera_observer_sha256'),
            'vehicle_observer_archive_sha256': sha(archive / 'record_vehicle_hold.py'),
            'assessor_archive_sha256': sha(archive / 'assess_integrated_trial.py'),
            'runner_archive_sha256': sha(archive / 'run_vehicle_trim_fixture.py'),
            'current_publisher_sha256': config.get('current_publisher_sha256'),
        }
        if any(value is None for key, value in executable.items()
               if key not in ('current_publisher_sha256',)):
            raise ValueError(f'Incomplete executable evidence: {archive}')
        profile = {'condition': condition, 'executable': executable,
                   'world_launch': config['commands']['world'],
                   'task_parameters': run['parameters']}
        key = json.dumps(profile, sort_keys=True)
        groups[key].append({'trial': archive.name, 'revision': run['revision'],
                            'integrated_pass': outcome['integrated_pass'],
                            'release_two_seconds_error_m': outcome.get('release', {}).get('error_at_two_seconds_m'),
                            'max_vehicle_position_error_m': outcome.get('hold', {}).get('max_position_error_m')})
    profiles = []
    for key, trials in groups.items():
        profile = json.loads(key)
        profiles.append({**profile, 'trials': trials, 'attempts': len(trials),
                         'passes': sum(trial['integrated_pass'] for trial in trials)})
    profiles.sort(key=lambda profile: profile['trials'][0]['trial'])
    return {'attempts': sum(profile['attempts'] for profile in profiles),
            'passes': sum(profile['passes'] for profile in profiles),
            'exact_profile_groups': len(profiles),
            'repeated_exact_profiles': sum(profile['attempts'] >= 2 for profile in profiles),
            'profiles': profiles,
            'note': 'Archived observer, runner and assessor hashes identify the archived helper files; '
                    'mission, reset, transit and camera hashes are recorded at runtime. '
                    'An archive-time helper can differ from the executed version if edited after a run. '
                    'Counts are descriptive and not a population success-rate estimate.'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archives', nargs='+', type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize(args.archives), indent=2))
