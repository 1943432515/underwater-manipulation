"""Record and verify the executable inputs for repeated integrated trials."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import time


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def git(repo, *args):
    return subprocess.check_output(['git', '-C', str(repo), *args], text=True).strip()


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--check', action='store_true')
parser.add_argument('--manifest', type=Path, required=True)
parser.add_argument('--repo', type=Path, required=True)
parser.add_argument('--runtime-package', type=Path, required=True)
parser.add_argument('--fixture', type=Path, required=True)
parser.add_argument('--clean-install', type=Path, required=True)
args = parser.parse_args()
repo = args.repo.resolve()
package = args.runtime_package.resolve()
fixture = args.fixture.resolve()
assert git(repo, 'status', '--porcelain') == '', 'Git worktree changed during frozen batch'
assert args.clean_install.is_dir(), args.clean_install
frozen = {
    'repo_head': git(repo, 'rev-parse', 'HEAD'),
    'fixture_path': str(fixture),
    'fixture_python_sha256': {path.name: digest(path) for path in sorted(fixture.glob('*.py'))},
    'runtime_package_path': str(package),
    'runtime_files_sha256': {
        name: digest(package / name) for name in (
            'scripts/autonomous_pick_place.py', 'scripts/reset_pick_place_trial.py',
            'urdf/bluerov2.xacro', 'urdf/hydrodynamics.xacro',
            'launch/world_launch.py', 'launch/moveit_planning_launch.py')},
    'clean_install_path': str(args.clean_install.resolve()),
}
if args.check:
    recorded = json.loads(args.manifest.read_text())
    assert recorded['frozen'] == frozen, 'Frozen executable inputs changed'
    print('PASS: frozen executable inputs match')
else:
    assert not args.manifest.exists(), args.manifest
    args.manifest.write_text(json.dumps({
        'frozen': frozen,
        'created_wall_unix_s': time.time(),
        'planned_trials': ['integrated_trial46', 'integrated_trial47', 'integrated_trial48'],
        'condition': {'target_world_xyz': [1.54, 0.05, -1.15],
                      'camera_tilt_rad': 0.147, 'camera_noise_stddev': 0.0,
                      'water_current_world_mps': [0.0, 0.0, 0.0],
                      'grasp_correction_gain': 0.75, 'jaw_open_angle_rad': 0.42},
        'note': 'All runs use the archived trial 45 fixture without edits. '
                'Only ROS domain, Gazebo partition and output directory vary.'
    }, indent=2) + '\n')
    print('WROTE: frozen batch manifest')
