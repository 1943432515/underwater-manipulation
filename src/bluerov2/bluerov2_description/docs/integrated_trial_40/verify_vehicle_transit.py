"""Exercise Gazebo transit and station keeping through the existing pose command."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.srv import GetPlanningScene
import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data


def xyz(position):
    return [position.x, position.y, position.z]


def angle_difference(a, b):
    a = [a.x, a.y, a.z, a.w]
    b = [b.x, b.y, b.z, b.w]
    norm = math.hypot(*a) * math.hypot(*b)
    if not math.isfinite(norm) or norm == 0.0:
        return math.inf
    return math.degrees(2 * math.acos(min(1.0, abs(sum(x * y for x, y in zip(a, b))) / norm)))


def verify(staging_x, record):
    rclpy.init(args=[])
    node = rclpy.create_node('vehicle_transit_verifier')
    node.set_parameters([Parameter('use_sim_time', value=True)])
    client = AsyncParameterClient(node, '/bluerov2/pose_and_arm_hold')
    command = None
    truth = None

    def on_command(message):
        nonlocal command
        command = (time.monotonic(), message)

    def on_truth(message):
        nonlocal truth
        truth = (time.monotonic(), message)

    node.create_subscription(PoseStamped, '/bluerov2/cmd_pose', on_command, 10)
    node.create_subscription(Pose, '/bluerov2/pose_gt', on_truth, qos_profile_sensor_data)

    def call(start_request, description, *, attempts=1, timeout_sec=10):
        for attempt in range(attempts):
            future = start_request()
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout_sec)
            if future.done() and future.result() is not None:
                return future.result()
            future.cancel()
            if attempt + 1 < attempts:
                node.get_logger().warning(f'{description} timed out; retrying read-only request')
        raise RuntimeError(f'{description} timed out')

    def set_offset(value):
        response = call(lambda: client.set_parameters([Parameter('pose_offset_xyz', value=value)]),
                        'Pose hold offset update')
        if len(response.results) != 1 or not response.results[0].successful:
            raise RuntimeError('Pose hold rejected the offset')

    def observe(goal, label):
        wall_started = time.monotonic()
        deadline = wall_started + 80.0
        holding_since = None
        maximum_hold_error = 0.0
        maximum_hold_angle = 0.0
        initial_error = None
        last_truth_received = None
        count = 0
        telemetry = []
        next_record = 0.0
        record['telemetry'][label] = telemetry
        rejections = Counter()
        diagnostics = {'rejection_counts': rejections, 'longest_valid_hold_sim_s': 0.0}
        record.setdefault('diagnostics', {})[label] = diagnostics
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if truth is None or command is None or now - truth[0] > .3 or now - command[0] > .5:
                if truth is None or command is None:
                    rejections['missing_feedback_polls'] += 1
                else:
                    rejections['stale_truth_polls'] += int(now - truth[0] > .3)
                    rejections['stale_command_polls'] += int(now - command[0] > .5)
                    diagnostics['last_rejected_feedback_age_wall_s'] = {
                        'truth': now - truth[0], 'command': now - command[0]}
                holding_since = None
                continue
            if truth[0] == last_truth_received:
                continue
            last_truth_received = truth[0]
            point = xyz(truth[1].position)
            error = math.dist(point, goal)
            angle = angle_difference(command[1].pose.orientation, truth[1].orientation)
            if initial_error is None:
                initial_error = error
            now_ns = node.get_clock().now().nanoseconds
            commanded = command[1].header.frame_id == 'world' and math.dist(xyz(command[1].pose.position), goal) < .001
            if now >= next_record:
                telemetry.append({'elapsed_wall_s': now - wall_started, 'sim_ns': now_ns,
                                  'truth_world_m': point, 'command_world_m': xyz(command[1].pose.position),
                                  'command_matches': commanded, 'position_error_m': error,
                                  'orientation_error_deg': angle})
                next_record = now + .25
            if not commanded or not math.isfinite(error) or error > .015 or angle > 5.0 or now_ns == 0:
                rejections['command_mismatch_samples'] += int(not commanded)
                rejections['position_rejection_samples'] += int(not math.isfinite(error) or error > .015)
                rejections['attitude_rejection_samples'] += int(angle > 5.0)
                rejections['missing_clock_samples'] += int(now_ns == 0)
                holding_since = None
                continue
            if holding_since is None:
                holding_since = now_ns
                maximum_hold_error = 0.0
                maximum_hold_angle = 0.0
                count = 0
            maximum_hold_error = max(maximum_hold_error, error)
            maximum_hold_angle = max(maximum_hold_angle, angle)
            count += 1
            diagnostics['longest_valid_hold_sim_s'] = max(
                diagnostics['longest_valid_hold_sim_s'], (now_ns - holding_since) / 1e9)
            if now_ns - holding_since >= 2_000_000_000:
                return {'label': label, 'goal_world_m': goal, 'initial_error_m': initial_error,
                        'final_truth_world_m': point, 'max_hold_error_m': maximum_hold_error,
                        'max_hold_orientation_error_deg': maximum_hold_angle,
                        'hold_samples': count, 'hold_sim_s': (now_ns - holding_since) / 1e9,
                        'elapsed_wall_s': now - wall_started}
        raise RuntimeError(f'Did not hold {label} within 15 mm and 5 degrees for two simulated seconds')

    initial_offset = None
    moved = False
    try:
        if not client.wait_for_services(timeout_sec=8):
            raise RuntimeError('Pose hold service unavailable')
        planning_scene = node.create_client(GetPlanningScene, '/get_planning_scene')
        if not planning_scene.wait_for_service(timeout_sec=8):
            raise RuntimeError('Cannot verify that the arm is unloaded')
        request = GetPlanningScene.Request()
        request.components.components = request.components.ROBOT_STATE_ATTACHED_OBJECTS
        scene = call(lambda: planning_scene.call_async(request), 'MoveIt unloaded-arm scene query',
                     attempts=3, timeout_sec=4).scene
        if scene.robot_state.attached_collision_objects:
            raise RuntimeError('Vehicle transit diagnostic requires an unloaded arm')
        original = call(lambda: client.get_parameters(['pose_offset_xyz']), 'Pose hold offset query').values
        if len(original) != 1 or len(original[0].double_array_value) != 3:
            raise RuntimeError('Existing pose offset is unavailable')
        initial_offset = list(original[0].double_array_value)
        deadline = time.monotonic() + 8
        while command is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if command is None or command[1].header.frame_id != 'world':
            raise RuntimeError('No initial world pose command')
        worksite = xyz(command[1].pose.position)
        staging = [worksite[0] + staging_x, *worksite[1:]]
        staging_offset = [initial_offset[0] + staging_x, *initial_offset[1:]]
        moved = True
        set_offset(staging_offset)
        record['legs'].append(observe(staging, 'staging'))
        set_offset(initial_offset)
        record['legs'].append(observe(worksite, 'worksite'))
        record['observed_return_displacement_m'] = math.dist(*(leg['final_truth_world_m'] for leg in record['legs']))
        if record['observed_return_displacement_m'] < abs(staging_x) - .030:
            raise RuntimeError('Independent truth did not confirm the required return displacement')
        moved = False
        record['status'] = 'completed'
    finally:
        try:
            if moved and initial_offset is not None:
                set_offset(initial_offset)
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--staging-x-m', type=float, default=-.10)
    args = parser.parse_args()
    if not math.isfinite(args.staging_x_m) or not -.25 <= args.staging_x_m <= -.05:
        parser.error('Use a negative x offset between -0.25 and -0.05 m in the clear ocean fixture')
    record = {'status': 'running', 'staging_x_m': args.staging_x_m, 'legs': [], 'telemetry': {},
              'note': 'Pose hold uses existing feedback. Independent Gazebo truth is paired by receipt freshness.'}
    with args.output.open('x', encoding='utf-8') as stream:
        try:
            verify(args.staging_x_m, record)
        except Exception as error:
            record.update(status='failed', error=str(error))
            raise
        finally:
            json.dump(record, stream, indent=2)
            stream.write('\n')
    print(json.dumps(record), flush=True)
