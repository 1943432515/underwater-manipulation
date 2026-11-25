"""Run a complete physical pick-and-place trial with full MoveIt evidence."""
import argparse
from contextlib import ExitStack
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory

base = Path(__file__).resolve().parents[1] / 'integrated_trial_45'
sys.path.insert(0, str(base))
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output-dir', type=Path, required=True)
parser.add_argument('--ros-domain-id', type=int, required=True)
parser.add_argument('--partition', required=True)
parser.add_argument('--revision', required=True)
parser.add_argument('--target-world-xyz', type=float, nargs=3, required=True)
parser.add_argument('--camera-tilt', type=float, required=True)
parser.add_argument('--camera-noise-stddev', type=float, default=0.0,
                    help='Gazebo camera Gaussian noise in normalized pixel units')
parser.add_argument('--water-current-xyz', type=float, nargs=3, default=(0.0, 0.0, 0.0),
                    help='Mean ocean current velocity in world coordinates, m/s')
parser.add_argument('--water-current-profile', choices=('constant', 'sine'), default='constant')
parser.add_argument('--water-current-amplitude-xyz', type=float, nargs=3, default=(0.0, 0.0, 0.0))
parser.add_argument('--water-current-frequency-hz', type=float, default=0.1)
parser.add_argument('--water-current-phase-rad', type=float, default=0.0)
parser.add_argument('--grasp-correction-gain', type=float, default=.5)
parser.add_argument('--jaw-open-angle', type=float, required=True)
parser.add_argument('--package', type=Path, required=True, help='Source directory of bluerov2_description')
parser.add_argument('--gui', action='store_true', help='Show the Gazebo window during the complete trial')
parser.add_argument('--visual-worksite', action='store_true',
                    help='Move the ROV to a camera selected worksite before the pick-and-place cycle')
parser.add_argument('--linger-seconds', type=float, default=0.0, help='Keep the GUI open after a successful trial')
args = parser.parse_args()
if not 0 <= args.linger_seconds <= 600 or not math.isfinite(args.linger_seconds):
    parser.error('linger-seconds must be finite and between 0 and 600')
if not 0 <= args.camera_noise_stddev <= 1:
    parser.error('Camera noise standard deviation must be between 0 and 1')
if not 0 < args.grasp_correction_gain <= 1:
    parser.error('Grasp correction gain must be in (0, 1]')
if args.jaw_open_angle is not None and not .08 < args.jaw_open_angle <= .5:
    parser.error('Jaw opening must exceed the closing setpoint and stay within 0.5 rad')
if args.target_world_xyz is not None and not all(math.isfinite(v) for v in args.target_world_xyz):
    parser.error('Target coordinates must be finite')
if not all(math.isfinite(v) for v in (*args.water_current_xyz, *args.water_current_amplitude_xyz,
                                      args.water_current_frequency_hz, args.water_current_phase_rad)):
    parser.error('Water current profile parameters must be finite')
if any(abs(base) + abs(amplitude) > 1 for base, amplitude in zip(args.water_current_xyz,
                                                                  args.water_current_amplitude_xyz)):
    parser.error('Water current components must remain within 1 m/s')
if args.water_current_profile == 'sine' and (args.water_current_frequency_hz <= 0 or not any(args.water_current_amplitude_xyz)):
    parser.error('Sine current requires positive frequency and nonzero amplitude')
if args.water_current_profile == 'constant' and any(args.water_current_amplitude_xyz):
    parser.error('Amplitude requires --water-current-profile sine')
package = args.package
if args.target_world_xyz is not None:
    if package is None:
        package = next((parent for parent in base.parents
                        if (parent / 'scripts/autonomous_pick_place.py').is_file()), None)
    if package is None or not (package / 'scripts/autonomous_pick_place.py').is_file():
        parser.error('Supply --package pointing to the bluerov2_description source package')
    package = package.resolve()
from run_physical_with_trajectory_evidence import capture_provenance
try:
    capture_provenance(package, args.revision)
except (OSError, subprocess.CalledProcessError, RuntimeError) as error:
    parser.error(f'Physical evaluation preflight failed: {error}')
pid_config = Path(get_package_share_directory('bluerov2_control')) / 'config/cascaded_pid.yaml'
out = args.output_dir.resolve()
out.mkdir(exist_ok=False)
env = dict(os.environ, ROS_DOMAIN_ID=str(args.ros_domain_id), GZ_PARTITION=args.partition)
commands = {
    'world': ['ros2', 'launch', 'bluerov2_description', 'world_launch.py', 'gui:=true' if args.gui else 'gui:=false',
              'spawn_test_target:=false', 'hull_cog_x:=-0.0135'],
    'moveit': ['ros2', 'launch', 'bluerov2_description', 'moveit_planning_launch.py'],
    'pose_hold': ['ros2', 'run', 'bluerov2_description', 'pose_hold_publisher.py', '--ros-args',
                  '-r', '__ns:=/bluerov2', '-p', 'use_sim_time:=true'],
    'pid': ['ros2', 'run', 'auv_control', 'cascaded_pid', '--ros-args', '-r', '__ns:=/bluerov2', '--params-file',
            str(pid_config),
            '-p', 'use_hydro:=false'],
}
if any(args.water_current_xyz) or args.water_current_profile == 'sine':
    commands['current'] = [sys.executable, str(base / 'publish_ocean_current.py'),
                           '--xyz', *(str(v) for v in args.water_current_xyz),
                           '--profile', args.water_current_profile,
                           '--amplitude-xyz', *(str(v) for v in args.water_current_amplitude_xyz),
                           '--frequency-hz', str(args.water_current_frequency_hz),
                           '--phase-rad', str(args.water_current_phase_rad),
                           '--output', str(out / 'current_samples.jsonl')]
if args.target_world_xyz is not None:
    world = commands['world']
    world[world.index('spawn_test_target:=false')] = 'spawn_test_target:=true'
    world.extend(('use_vision_target:=true', 'vision_projection_model:=sphere_conic'))
    commands['contacts'] = ['ros2', 'launch', 'bluerov2_description', 'contact_diagnostics.launch.py']
    commands['truth'] = ['ros2', 'launch', 'bluerov2_description', 'perception_truth_bridge.launch.py']
    commands['vehicle_hold'] = [sys.executable, str(base / 'record_vehicle_hold.py'), str(out)]
if args.camera_noise_stddev:
    commands['world'].append(f'camera_noise_stddev:={args.camera_noise_stddev}')
(out / 'configuration.json').write_text(json.dumps({'commands': commands, 'ros_domain_id': env['ROS_DOMAIN_ID'],
                                                      'gazebo_partition': env['GZ_PARTITION'], 'revision': args.revision,
                                                      'target_world_xyz': args.target_world_xyz, 'camera_tilt_rad': args.camera_tilt,
                                                      'camera_noise_stddev': args.camera_noise_stddev,
                                                      'water_current_world_mps': args.water_current_xyz,
                                                      'water_current_profile': args.water_current_profile,
                                                      'water_current_amplitude_world_mps': args.water_current_amplitude_xyz,
                                                      'water_current_frequency_hz': args.water_current_frequency_hz,
                                                      'water_current_phase_rad': args.water_current_phase_rad,
                                                      'current_publisher_sha256': (hashlib.sha256(
                                                          (base / 'publish_ocean_current.py').read_bytes()).hexdigest()
                                                          if 'current' in commands else None),
                                                      'transit_verifier_sha256': hashlib.sha256(
                                                          (base / 'verify_vehicle_transit.py').read_bytes()).hexdigest(),
                                                      'visual_worksite': args.visual_worksite,
                                                      'visual_worksite_sha256': (hashlib.sha256(
                                                          (base / 'target_relative_worksite.py').read_bytes()).hexdigest()
                                                          if args.visual_worksite else None),
                                                      'grasp_correction_gain': args.grasp_correction_gain,
                                                      'jaw_open_angle_rad': args.jaw_open_angle,
                                                      'manipulation_dir': 'manipulation',
                                                      'complete_moveit_trajectory_evidence': True}, indent=2) + '\n')


def stop(process):
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    process.wait(timeout=10)


with ExitStack() as stack:
    processes = {}

    def start(name):
        stream = stack.enter_context((out / f'{name}.log').open('w'))
        process = subprocess.Popen(commands[name], stdout=stream, stderr=subprocess.STDOUT, env=env,
                                   start_new_session=True)
        processes[name] = process
        stack.callback(stop, process)

    start('world')
    start('moveit')
    start('pose_hold')
    if args.target_world_xyz is not None:
        start('contacts')
        start('truth')
    deadline = time.monotonic() + 100
    while time.monotonic() < deadline:
        if any(process.poll() is not None for process in processes.values()):
            raise RuntimeError('A simulation launch stopped before readiness')
        world = (out / 'world.log').read_text(errors='replace')
        moveit = (out / 'moveit.log').read_text(errors='replace')
        hold = (out / 'pose_hold.log').read_text(errors='replace')
        if 'Robot initialized' in world and 'You can start planning now' in moveit and 'Arm reached its hold target' in hold:
            break
        time.sleep(1)
    else:
        raise TimeoutError('Timed out waiting for controllers and MoveIt')

    start('pid')
    deadline = time.monotonic() + 60
    while time.monotonic() < deadline:
        if any(process.poll() is not None for process in processes.values()):
            raise RuntimeError('A simulation process stopped before transit')
        hold = (out / 'pose_hold.log').read_text(errors='replace')
        try:
            response = subprocess.run(['ros2', 'param', 'list', '/bluerov2/cascaded_pid', '--no-daemon',
                                       '--spin-time', '2'], capture_output=True, text=True, env=env, timeout=6)
        except subprocess.TimeoutExpired:
            continue
        if 'x.Kp' in response.stdout and 'Arm reached its hold target' in hold:
            break
        time.sleep(1)
    else:
        raise TimeoutError('Timed out waiting for PID parameters and arm hold')

    if 'current' in commands:
        start('current')
        deadline = time.monotonic() + 35
        current_samples = out / 'current_samples.jsonl'
        while time.monotonic() < deadline:
            if processes['current'].poll() is not None:
                raise RuntimeError('Ocean-current publisher stopped before transit')
            if current_samples.exists() and current_samples.stat().st_size:
                break
            time.sleep(.1)
        else:
            raise TimeoutError('Ocean-current bridge did not accept current before transit')

    if args.target_world_xyz is not None:
        start('vehicle_hold')
    with (out / 'transit.log').open('w') as stream:
        result = subprocess.run([sys.executable, str(base / 'verify_vehicle_transit.py'), '--output',
                                 str(out / 'transit.json')], stdout=stream, stderr=subprocess.STDOUT, env=env)
    if result.returncode != 0:
        raise RuntimeError(f'Vehicle transit failed, see {out / "transit.log"}')
    print('TRANSIT_OK', flush=True)
    if args.target_world_xyz is not None:
        if args.camera_tilt is not None:
            subprocess.run([sys.executable, str(base / 'set_camera_tilt.py'), '--angle', str(args.camera_tilt),
                            '--output', str(out / 'camera_tilt.json')], env=env, check=True)
        visual_worksite = None
        if args.visual_worksite:
            with (out / 'visual_reset.log').open('w') as stream:
                reset = subprocess.run([sys.executable, str(package / 'scripts/reset_pick_place_trial.py'),
                                        '--ros-args', '-p', f'target_world_xyz:={args.target_world_xyz}'],
                                       stdout=stream, stderr=subprocess.STDOUT, env=env)
            if reset.returncode:
                raise RuntimeError(f'Visual worksite target reset failed, see {out / "visual_reset.log"}')
            with (out / 'visual_worksite.log').open('w') as stream:
                selection = subprocess.run([sys.executable, str(base / 'target_relative_worksite.py'),
                                            '--output', str(out / 'visual_worksite.json')],
                                           stdout=stream, stderr=subprocess.STDOUT, env=env)
            if selection.returncode:
                raise RuntimeError(f'Visual worksite selection failed, see {out / "visual_worksite.log"}')
            visual_worksite = json.loads((out / 'visual_worksite.json').read_text())
            print('VISUAL_WORKSITE_OK', flush=True)
        command = [sys.executable, str(Path(__file__).resolve().parent / 'run_physical_with_trajectory_evidence.py'),
                   '--package', str(package),
                   '--output-dir', str(out / 'manipulation'), '--revision', args.revision,
                   '--target-world-xyz', *(str(v) for v in args.target_world_xyz),
                   '--parameter', 'grasp_alignment_tolerance:=0.003',
                   '--parameter', f'grasp_correction_gain:={args.grasp_correction_gain}']
        if visual_worksite is not None:
            command.extend(('--parameter', f'place_position:={visual_worksite["fixed_place_base_m"]}'))
        if args.jaw_open_angle is not None:
            command.extend(('--parameter', f'jaw_open_angle:={args.jaw_open_angle}'))
        result = subprocess.run(command, env=env)
        if 'current' in commands:
            captured = (out / 'current_samples.jsonl').read_text()
            lines = captured.splitlines()
            if captured and not captured.endswith('\n'):
                lines = lines[:-1]
            rows = [json.loads(line) for line in lines]
            gaps = [b['wall_unix_s'] - a['wall_unix_s'] for a, b in zip(rows, rows[1:])]
            observed_ranges = [max((row['xyz_mps'][axis] for row in rows), default=0.0)
                               - min((row['xyz_mps'][axis] for row in rows), default=0.0)
                               for axis in range(3)]
            elapsed_span = rows[-1]['sim_time_s'] - rows[0]['sim_time_s'] if len(rows) >= 2 else 0.0
            waveform_observed = (args.water_current_profile == 'constant' or
                                 (elapsed_span >= 1 / args.water_current_frequency_hz and
                                  any(span >= abs(amplitude) for span, amplitude in
                                      zip(observed_ranges, args.water_current_amplitude_xyz) if amplitude)))
            summary = {'requested_world_mps': args.water_current_xyz,
                       'profile': args.water_current_profile,
                       'amplitude_world_mps': args.water_current_amplitude_xyz,
                       'frequency_hz': args.water_current_frequency_hz,
                       'observed_component_ranges_mps': observed_ranges,
                       'observed_elapsed_span_s': elapsed_span,
                       'waveform_observed': waveform_observed,
                       'connectivity_log_rows': len(rows),
                       'min_ros_subscribers': min((row['ros_subscribers'] for row in rows), default=0),
                       'max_sample_gap_wall_s': max(gaps, default=None),
                       'last_sample_age_wall_s': time.time() - rows[-1]['wall_unix_s'] if rows else None,
                       'publisher_alive_at_mission_end': processes['current'].poll() is None}
            summary['current_delivery_ok'] = bool(
                summary['publisher_alive_at_mission_end'] and len(rows) >= 2
                and summary['min_ros_subscribers'] >= 1 and waveform_observed
                and summary['max_sample_gap_wall_s'] <= 2
                and summary['last_sample_age_wall_s'] <= 2)
            (out / 'current_delivery_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        processes['vehicle_hold'].wait(timeout=10)
        from assess_integrated_trial import assess
        assessment = assess(out)
        (out / 'analysis.json').write_text(json.dumps(assessment, indent=2) + '\n')
        if args.gui and args.linger_seconds and result.returncode == 0 and assessment['integrated_pass']:
            print(f'GUI_DEMO_COMPLETE_KEEPING_WINDOW_OPEN_FOR_{args.linger_seconds:g}_SECONDS', flush=True)
            time.sleep(args.linger_seconds)
        raise SystemExit(result.returncode or (0 if assessment['integrated_pass'] else 1))
