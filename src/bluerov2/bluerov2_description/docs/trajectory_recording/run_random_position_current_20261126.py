"""Frozen random visible-workspace target positions, paired current profiles."""
import argparse
import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import time

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--plan-only', action='store_true')
args = parser.parse_args()

revision = 'f1bc4cc75cdc5f6643eeb326c39efd8f676b2bcc'
seed = 20261126
package = Path('/home/qx012/underwater_ws_gitlab_snapshot/src/bluerov2/bluerov2_description')
runner = package / 'docs/trajectory_recording/run_integrated_with_trajectory_evidence.py'
root = Path('/home/qx012/random_positions_current_20261126')
rng = random.Random(seed)
positions = []
while len(positions) < 8:
    candidate = (round(rng.uniform(1.502, 1.538), 3), round(rng.uniform(.084, .156), 3), -1.15)
    if candidate not in positions and all(math.dist(candidate, old) >= .015 for old in positions):
        positions.append(candidate)

plan = {
    'revision': revision, 'seed': seed,
    'sampled_rectangle_m': {'x': [1.502, 1.538], 'y': [.084, .156], 'z': -1.15},
    'min_position_separation_m': .015,
    'positions_world_m': positions,
    'conditions': {'camera_noise_stddev': .12, 'camera_tilt_rad': .147,
                   'grasp_correction_gain': .75, 'jaw_open_angle_rad': .42,
                   'constant_current_world_mps': [0, .1, 0],
                   'sine_current_mean_world_mps': [0, .1, 0],
                   'sine_current_amplitude_world_mps': [0, .05, 0],
                   'sine_frequency_hz': .1},
}
print(json.dumps(plan, indent=2), flush=True)
if args.plan_only:
    raise SystemExit(0)

root.mkdir(exist_ok=False)
(root / 'plan.json').write_text(json.dumps(plan, indent=2) + '\n')
for index, position in enumerate(positions, start=1):
    order = ('constant', 'sine') if index % 2 else ('sine', 'constant')
    for profile in order:
        trial = root / f'position_{index:02d}_{profile}'
        command = [sys.executable, str(runner), '--package', str(package),
                   '--output-dir', str(trial), '--ros-domain-id', '230',
                   '--partition', f'random_position_{index:02d}_{profile}',
                   '--revision', revision,
                   '--target-world-xyz', *(str(value) for value in position),
                   '--camera-tilt', '0.147', '--camera-noise-stddev', '0.12',
                   '--water-current-xyz', '0', '0.10', '0',
                   '--grasp-correction-gain', '0.75', '--jaw-open-angle', '0.42',
                   '--visual-worksite']
        if profile == 'sine':
            command += ['--water-current-profile', 'sine',
                        '--water-current-amplitude-xyz', '0', '0.05', '0',
                        '--water-current-frequency-hz', '0.1']
        print(f'START position={index} xyz={position} profile={profile}', flush=True)
        started = time.time()
        with (root / f'position_{index:02d}_{profile}.log').open('x') as log:
            completed = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, env=os.environ.copy())
        analysis_path = trial / 'analysis.json'
        analysis = json.loads(analysis_path.read_text()) if analysis_path.exists() else {}
        record = {'position_index': index, 'target_world_xyz': position,
                  'profile': profile, 'trial_dir': str(trial),
                  'exit_code': completed.returncode,
                  'integrated_pass': analysis.get('integrated_pass'),
                  'manipulation_status': analysis.get('manipulation_status'),
                  'current_delivery_pass': analysis.get('current_delivery_pass'),
                  'duration_wall_s': time.time() - started}
        with (root / 'progress.jsonl').open('a') as output:
            output.write(json.dumps(record) + '\n')
        print('DONE ' + json.dumps(record), flush=True)
        if not analysis_path.exists():
            raise RuntimeError(f'Missing analysis.json at {trial}; stop and investigate')
        time.sleep(15)
