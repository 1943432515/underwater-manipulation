#!/usr/bin/env python3
"""Read-only post-release audit using Gazebo truth and MoveIt scene state."""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.srv import GetPlanningScene
from rclpy.qos import qos_profile_sensor_data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=5.0)
    parser.add_argument('--reference-world', type=float, nargs=3)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be positive and finite')
    if args.reference_world and not all(math.isfinite(v) for v in args.reference_world):
        parser.error('--reference-world must be finite')
    rclpy.init(args=[])
    node = rclpy.create_node('release_ground_truth_audit')
    samples = []

    def receive(msg):
        xyz = [msg.position.x, msg.position.y, msg.position.z]
        if all(math.isfinite(v) for v in xyz):
            samples.append({'received_monotonic_s': time.monotonic(),
                            'received_sim_ns': node.get_clock().now().nanoseconds,
                            'xyz_m': xyz})

    subscription = node.create_subscription(Pose, '/bluerov2/target_pose_gt', receive, qos_profile_sensor_data)
    try:
        # Record reception times explicitly: geometry_msgs/Pose has no source stamp.
        node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        # DDS discovery may take longer than a short requested sample window.
        ready_deadline = time.monotonic() + 10.0
        while rclpy.ok() and not samples and time.monotonic() < ready_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not samples:
            raise RuntimeError('No live Gazebo target samples within 10 seconds')
        deadline = time.monotonic() + args.seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if len(samples) < 2:
            raise RuntimeError('Need at least two live Gazebo target samples')
        client = node.create_client(GetPlanningScene, '/get_planning_scene')
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('MoveIt scene service unavailable')
        request = GetPlanningScene.Request()
        request.components.components = 4 | 16  # attached objects and world geometry
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done() or future.result() is None:
            raise RuntimeError('MoveIt scene query did not complete')
        scene = future.result().scene
        xyz = [sample['xyz_m'] for sample in samples]
        mean = [sum(p[i] for p in xyz) / len(xyz) for i in range(3)]
        result = {
            'source': '/bluerov2/target_pose_gt',
            'frame': 'world (from configured Gazebo model pose publisher; Pose has no header)',
            'sample_count': len(xyz),
            'reception_span_wall_s': samples[-1]['received_monotonic_s'] - samples[0]['received_monotonic_s'],
            'mean_xyz_m': mean,
            'first_to_last_distance_m': math.dist(xyz[0], xyz[-1]),
            'axis_range_m': [max(p[i] for p in xyz)-min(p[i] for p in xyz) for i in range(3)],
            'attached_object_ids': [o.object.id for o in scene.robot_state.attached_collision_objects],
            'world_object_ids': [o.id for o in scene.world.collision_objects],
            'samples': samples,
            'note': 'Post-release observation only; no task success or placement tolerance is inferred.'
        }
        if args.reference_world is not None:
            result['reference_world_xyz_m'] = args.reference_world
            result['mean_distance_to_reference_m'] = math.dist(mean, args.reference_world)
        output = Path(args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps({k: v for k, v in result.items() if k != 'samples'}, indent=2))
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
