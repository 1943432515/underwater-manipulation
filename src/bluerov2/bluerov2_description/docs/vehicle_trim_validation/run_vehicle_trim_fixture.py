"""Start a dedicated Gazebo world and verify transit with modeled ballast trim."""
from contextlib import ExitStack
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

base = Path(__file__).resolve().parent
out = base / 'vehicle_trim_fixture_03'
out.mkdir(exist_ok=False)
env = dict(os.environ, ROS_DOMAIN_ID='170', GZ_PARTITION='vehicle_trim_validation_03')
commands = {
    'world': ['ros2', 'launch', 'bluerov2_description', 'world_launch.py', 'gui:=false',
              'spawn_test_target:=false', 'hull_cog_x:=-0.0135'],
    'moveit': ['ros2', 'launch', 'bluerov2_description', 'moveit_planning_launch.py'],
    'pose_hold': ['ros2', 'run', 'bluerov2_description', 'pose_hold_publisher.py', '--ros-args',
                  '-r', '__ns:=/bluerov2', '-p', 'use_sim_time:=true'],
    'pid': ['ros2', 'run', 'auv_control', 'cascaded_pid', '--ros-args', '-r', '__ns:=/bluerov2', '--params-file',
            '/home/qx012/underwater_ws/install/bluerov2_control/share/bluerov2_control/config/cascaded_pid.yaml',
            '-p', 'use_hydro:=false'],
}
(out / 'configuration.json').write_text(json.dumps({'commands': commands, 'ros_domain_id': env['ROS_DOMAIN_ID'],
                                                      'gazebo_partition': env['GZ_PARTITION']}, indent=2) + '\n')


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

    with (out / 'transit.log').open('w') as stream:
        result = subprocess.run([sys.executable, str(base / 'verify_vehicle_transit.py'), '--output',
                                 str(out / 'transit.json')], stdout=stream, stderr=subprocess.STDOUT, env=env)
    print((out / 'transit.log').read_text(), end='', flush=True)
    raise SystemExit(result.returncode)
