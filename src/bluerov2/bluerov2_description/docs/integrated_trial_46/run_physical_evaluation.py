"""Record a camera-driven physical pick-and-place evaluation at a specified target."""
import argparse
from contextlib import ExitStack
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

from evaluate_release_accuracy import evaluate


def run_trial(args):
    base = Path(__file__).resolve().parent
    scripts = args.package / 'scripts'
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=False)
    parameters = {'transport_mode': 'physical_contact', 'ik_wrist_roll_seed': 0.0,
                  'pregrasp_distance': .13, 'physical_pregrasp_lateral_offset': -.06,
                  'physical_release_ramp_seconds': 0.0, 'position_tolerance': .003}
    for override in args.parameter:
        name, separator, value = override.partition(':=')
        if not name or not separator or not value or name == 'transport_mode':
            raise ValueError(f'Invalid evaluation parameter override: {override}')
        parameters[name] = value
    place_goal = json.loads(parameters.get('place_position', '[0.55, 0.20, -0.12]'))
    if not isinstance(place_goal, list) or len(place_goal) != 3 or not all(
            isinstance(value, (int, float)) and math.isfinite(value) for value in place_goal):
        raise ValueError('place_position must be a finite three-vector')
    state = {'revision': args.revision, 'target_world_xyz': args.target_world_xyz,
             'parameters': parameters, 'status': 'running', 'phase': 'reset',
             'ros_domain_id': os.environ.get('ROS_DOMAIN_ID'), 'gz_partition': os.environ.get('GZ_PARTITION'),
             'mission_script_sha256': hashlib.sha256((scripts / 'autonomous_pick_place.py').read_bytes()).hexdigest(),
             'reset_script_sha256': hashlib.sha256((scripts / 'reset_pick_place_trial.py').read_bytes()).hexdigest(),
             'camera_observer_sha256': {
                 name: hashlib.sha256((base / name).read_bytes()).hexdigest()
                 for name in ('record_camera_world_accuracy.py', 'trial_manifest.py')
             }}

    def save():
        pending = out / 'run.json.tmp'
        pending.write_text(json.dumps(state, indent=2) + '\n')
        pending.replace(out / 'run.json')

    def run(path, arguments, logfile):
        with (out / logfile).open('w') as stream:
            return subprocess.run([sys.executable, str(path), *arguments], stdout=stream,
                                  stderr=subprocess.STDOUT).returncode

    def stop(process):
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    save()
    with ExitStack() as stack:
        try:
            observers = (
                ('observer', base / 'record_physical_truth_window.py',
                 ['--output', str(out / 'truth.json'), '--timeout', '900',
                  '--goal-base', *(str(value) for value in place_goal)]),
                ('contacts', base / 'record_physical_contacts_normals.py', ['--output-dir', str(out / 'contacts'), '--timeout', '900']),
                ('approach', scripts / 'record_approach_trace.py', ['--output-dir', str(out / 'approach'), '--seconds', '900']),
                ('release_source', base / 'record_release_source_truth.py',
                 [str(out), '--goal-base', *(str(value) for value in place_goal)]),
                ('camera', base / 'record_camera_world_accuracy.py', [str(out)]),
            )
            processes = {}
            for name, script, arguments in observers:
                stream = stack.enter_context((out / f'{name}.txt').open('w'))
                process = subprocess.Popen([sys.executable, str(script), *arguments], stdout=stream,
                                           stderr=subprocess.STDOUT)
                stack.callback(stop, process)
                processes[name] = process

            state['reset_exit_code'] = run(scripts / 'reset_pick_place_trial.py',
                                           ['--ros-args', '-p', f'target_world_xyz:={args.target_world_xyz}'], 'reset.txt')
            if state['reset_exit_code'] != 0:
                raise RuntimeError('Reset failed')
            state['phase'] = 'mission'
            save()
            print('RESET_OK; PHYSICAL_MISSION_START', flush=True)
            started = time.monotonic()
            overrides = [part for name, value in parameters.items() for part in ('-p', f'{name}:={value}')]
            state['mission_exit_code'] = run(scripts / 'autonomous_pick_place.py', ['--ros-args', *overrides], 'mission.txt')
            state['mission_wall_s'] = time.monotonic() - started
            if state['mission_exit_code'] != 0:
                raise RuntimeError('Physical mission failed; current robot state retained')

            state['phase'] = 'truth'
            save()
            state['observer_exit_code'] = processes['observer'].wait(timeout=15)
            if state['observer_exit_code'] != 0:
                raise RuntimeError('Physical release truth incomplete')
            state['phase'] = 'scene_audit'
            save()
            state['audit_exit_code'] = run(scripts / 'audit_release.py',
                                           ['--seconds', '1', '--output', str(out / 'scene_audit.json')], 'scene_audit.txt')
            if state['audit_exit_code'] != 0:
                raise RuntimeError('Scene audit failed')
            audit = json.loads((out / 'scene_audit.json').read_text())
            if audit['attached_object_ids'] or 'carry_sphere_test' not in audit['world_object_ids']:
                raise RuntimeError('Invalid final scene')
            state['source_observer_exit_code'] = processes['release_source'].wait(timeout=15)
            state['camera_observer_exit_code'] = processes['camera'].wait(timeout=5)
            state.update(status='workflow_completed', phase='done')
        except (Exception, KeyboardInterrupt) as error:
            state.update(status='failed', failure=str(error))
        finally:
            save()

    if (out / 'contacts/trace.jsonl').exists():
        accuracy = evaluate(out, .006)
        (out / 'release_accuracy.json').write_text(json.dumps(accuracy, indent=2) + '\n')
        print(json.dumps(accuracy), flush=True)
    return state['status'] == 'workflow_completed'


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--package', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--revision', required=True)
    parser.add_argument('--target-world-xyz', type=float, nargs=3, required=True)
    parser.add_argument('--parameter', action='append', default=[], metavar='NAME:=VALUE')
    args = parser.parse_args()
    if not all(math.isfinite(value) for value in args.target_world_xyz):
        parser.error('Target coordinates must be finite')
    raise SystemExit(0 if run_trial(args) else 1)
