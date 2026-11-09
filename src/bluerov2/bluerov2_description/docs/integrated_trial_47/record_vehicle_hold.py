"""Record independent vehicle position and attitude across the integrated trial."""
import argparse
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Pose, PoseStamped
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String

from verify_vehicle_transit import angle_difference, xyz
from trial_manifest import trial_has_ended


def record(root):
    rclpy.init(args=[])
    node = rclpy.create_node('integrated_vehicle_truth_observer')
    node.set_parameters([Parameter('use_sim_time', value=True)])
    command = None
    phase = 'startup_or_transit'
    next_sample_ns = 0
    stages = {}
    output = root / 'vehicle_hold_trace.jsonl'
    phase_output = root / 'vehicle_phase_events.jsonl'

    def on_command(message):
        nonlocal command
        command = (time.monotonic(), message)

    def on_phase(message):
        nonlocal phase
        phase = message.data
        phase_stream.write(json.dumps({'phase': phase, 'receipt_sim_ns': node.get_clock().now().nanoseconds,
                                       'wall_unix_s': time.time()}) + '\n')
        phase_stream.flush()

    def on_truth(message):
        nonlocal next_sample_ns
        if command is None or time.monotonic() - command[0] > .3:
            return
        now = node.get_clock().now().nanoseconds
        if now <= 0 or now < next_sample_ns:
            return
        next_sample_ns = now + 100_000_000
        target = command[1].pose
        error = math.dist(xyz(message.position), xyz(target.position))
        angle = angle_difference(message.orientation, target.orientation)
        if not math.isfinite(error) or not math.isfinite(angle):
            return
        row = {'receipt_sim_ns': now, 'phase_at_receipt': phase, 'position_error_m': error,
               'attitude_error_deg': angle, 'vehicle_world_m': xyz(message.position), 'goal_world_m': xyz(target.position)}
        stream.write(json.dumps(row) + '\n')
        stream.flush()
        stage = stages.setdefault(phase, {'samples': 0, 'max_position_error_m': 0.0, 'max_attitude_error_deg': 0.0})
        stage['samples'] += 1
        stage['max_position_error_m'] = max(stage['max_position_error_m'], error)
        stage['max_attitude_error_deg'] = max(stage['max_attitude_error_deg'], angle)

    node.create_subscription(PoseStamped, '/bluerov2/cmd_pose', on_command, 10)
    node.create_subscription(String, '/bluerov2/manipulation_phase', on_phase, QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Pose, '/bluerov2/pose_gt', on_truth, qos_profile_sensor_data)
    try:
        with output.open('x', encoding='utf-8') as stream, phase_output.open('x', encoding='utf-8') as phase_stream:
            started = time.monotonic()
            next_check = started
            config = json.loads((root / 'configuration.json').read_text())
            run = root / config.get('manipulation_dir', 'physical_trial18') / 'run.json'
            while rclpy.ok() and time.monotonic() - started < 800:
                rclpy.spin_once(node, timeout_sec=.03)
                now = time.monotonic()
                if now >= next_check:
                    next_check = now + .5
                    if trial_has_ended(run):
                        break
                    transit = root / 'transit.json'
                    if transit.exists() and transit.stat().st_size and '"status": "failed"' in transit.read_text():
                        break
    finally:
        node.destroy_node()
        rclpy.shutdown()
    (root / 'vehicle_hold_summary.json').write_text(json.dumps(stages, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    record(args.root)
