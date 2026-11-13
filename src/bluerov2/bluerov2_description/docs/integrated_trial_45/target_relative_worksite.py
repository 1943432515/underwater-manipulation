#!/usr/bin/env python3
"""Move the ROV to a camera selected worksite and verify station keeping."""

import argparse
import json
import math
import time
from pathlib import Path

import rclpy
import tf2_geometry_msgs  # noqa: F401
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformException, TransformListener


def xyz(p):
    return [p.x, p.y, p.z]


def spin_future(node, future, label):
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    if not future.done() or future.result() is None:
        raise RuntimeError(f'{label} timed out')
    return future.result()


def run(args):
    rclpy.init(args=[])
    node = rclpy.create_node('target_relative_worksite')
    node.set_parameters([Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    client = AsyncParameterClient(node, '/bluerov2/pose_and_arm_hold')
    samples = {'detection': None, 'command': None, 'truth': None}

    def receive(key, message):
        samples[key] = (time.monotonic(), message)

    node.create_subscription(PoseStamped, '/bluerov2/detected_object_pose',
                             lambda msg: receive('detection', msg), 10)
    node.create_subscription(PoseStamped, '/bluerov2/cmd_pose',
                             lambda msg: receive('command', msg), 10)
    node.create_subscription(Pose, '/bluerov2/pose_gt',
                             lambda msg: receive('truth', msg), qos_profile_sensor_data)
    record = {'status': 'running', 'desired_target_base_m': list(args.target_base_xyz),
              'maximum_move_m': args.maximum_move_m}
    previous_offset = None
    changed = False
    try:
        if not client.wait_for_services(timeout_sec=10):
            raise RuntimeError('Pose hold parameter service unavailable')
        response = spin_future(node, client.get_parameters(['pose_offset_xyz']), 'Read pose offset')
        previous_offset = list(response.values[0].double_array_value)
        if len(previous_offset) != 3:
            raise RuntimeError('Pose offset is not a three-vector')
        deadline = time.monotonic() + 30
        target_world = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            detection = samples['detection']
            command = samples['command']
            truth = samples['truth']
            if any(s is None or now - s[0] > .5 for s in (detection, command, truth)):
                continue
            if command[1].header.frame_id != 'world':
                raise RuntimeError('Pose command is not in world frame')
            stamp = detection[1].header.stamp
            age = node.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
            if not 0 <= age <= 10**9:
                continue
            try:
                target_world = buffer.transform(detection[1], 'world').pose.position
                world_to_base = buffer.lookup_transform('world', 'bluerov2/base_link', rclpy.time.Time())
            except TransformException:
                continue
            break
        if target_world is None:
            raise RuntimeError('No fresh camera target with a valid world transform')
        q = world_to_base.transform.rotation
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if norm < .99 or norm > 1.01:
            raise RuntimeError('Invalid base orientation')
        x, y, z = args.target_base_xyz
        # Rotate the desired target position from the ROV base into world coordinates.
        cross = [q.y*z - q.z*y, q.z*x - q.x*z, q.x*y - q.y*x]
        second = [q.y*cross[2] - q.z*cross[1],
                  q.z*cross[0] - q.x*cross[2], q.x*cross[1] - q.y*cross[0]]
        rotated = [v + 2*(q.w*c + s) for v, c, s in zip((x, y, z), cross, second)]
        goal = [a - b for a, b in zip(xyz(target_world), rotated)]
        command_position = xyz(command[1].pose.position)
        displacement = [a - b for a, b in zip(goal, command_position)]
        distance = math.dist(goal, command_position)
        record.update(camera_target_world_m=xyz(target_world), initial_command_world_m=command_position,
                      goal_world_m=goal, requested_move_world_m=displacement,
                      requested_move_m=distance)
        if not math.isfinite(distance) or distance > args.maximum_move_m:
            raise RuntimeError('Visual worksite is outside the allowed local move')
        new_offset = [a + b for a, b in zip(previous_offset, displacement)]
        result = spin_future(node, client.set_parameters([Parameter('pose_offset_xyz', value=new_offset)]),
                             'Set visual worksite')
        if len(result.results) != 1 or not result.results[0].successful:
            raise RuntimeError('Pose hold rejected visual worksite')
        changed = True
        deadline = time.monotonic() + 80
        hold_since = None
        last_truth_time = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            truth = samples['truth']
            command = samples['command']
            if truth is None or command is None or now - truth[0] > .3 or now - command[0] > .5:
                hold_since = None
                continue
            if truth[0] == last_truth_time:
                continue
            last_truth_time = truth[0]
            error = math.dist(xyz(truth[1].position), goal)
            commanded = command[1].header.frame_id == 'world' and math.dist(
                xyz(command[1].pose.position), goal) < .001
            sim_ns = node.get_clock().now().nanoseconds
            if not commanded or error > .015 or sim_ns == 0:
                hold_since = None
                continue
            if hold_since is None:
                hold_since = sim_ns
            if sim_ns - hold_since >= 2*10**9:
                marker = PoseStamped()
                marker.header.frame_id = 'world'
                marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = args.fixed_place_world_xyz
                marker.pose.orientation.w = 1.0
                try:
                    fixed_place_base = xyz(buffer.transform(marker, 'bluerov2/base_link').pose.position)
                except TransformException as error:
                    raise RuntimeError(f'Fixed place marker transform unavailable: {error}') from error
                record.update(status='completed', final_truth_world_m=xyz(truth[1].position),
                              final_error_m=error, hold_sim_s=(sim_ns-hold_since)/10**9,
                              final_offset_xyz=new_offset, fixed_place_world_m=args.fixed_place_world_xyz,
                              fixed_place_base_m=fixed_place_base)
                return record
        raise RuntimeError('ROV did not hold the visual worksite within 15 mm for two simulated seconds')
    except Exception as error:
        record.update(status='failed', error=str(error))
        if changed and previous_offset is not None:
            try:
                spin_future(node, client.set_parameters([Parameter('pose_offset_xyz', value=previous_offset)]),
                            'Restore pose offset')
            except Exception as restore_error:
                record['restore_error'] = str(restore_error)
        raise
    finally:
        args.output.write_text(json.dumps(record, indent=2) + '\n')
        del listener
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--target-base-xyz', nargs=3, type=float, default=[.54, .05, -.15])
    parser.add_argument('--maximum-move-m', type=float, default=.2)
    parser.add_argument('--fixed-place-world-xyz', nargs=3, type=float, default=[1.55, .20, -1.12])
    arguments = parser.parse_args()
    if not all(math.isfinite(v) for v in arguments.target_base_xyz + arguments.fixed_place_world_xyz):
        parser.error('Coordinates must be finite')
    run(arguments)
