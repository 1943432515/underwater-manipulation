"""Measure camera target error against independent source-stamped Gazebo truth."""
import argparse
from bisect import bisect_left
from collections import deque
import json
import math
from pathlib import Path
import statistics
import time
from trial_manifest import trial_has_ended

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_pose_stamped
from tf2_ros import Buffer, TransformException, TransformListener


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def xyz(point):
    return [point.x, point.y, point.z]


def phase_metrics(rows):
    result = {}
    for phase in sorted({row['phase_at_receipt'] for row in rows}):
        errors = [row['error_m'] for row in rows if row['phase_at_receipt'] == phase]
        result[phase] = {'samples': len(errors), 'median_error_m': statistics.median(errors),
                         'max_error_m': max(errors), 'within_3mm': sum(error <= .003 for error in errors)}
    return result


def measure(output, initial_phase):
    rclpy.init()
    node = rclpy.create_node('camera_world_accuracy_observer')
    node.set_parameters([Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    truth = deque(maxlen=1500)
    detections = deque()
    phase = initial_phase
    rows = []
    discarded = 0

    def on_phase(message):
        nonlocal phase
        phase = message.data

    def on_detection(message):
        if phase in ('approach_started', 'visual_lock_acquired'):
            detections.append((time.monotonic(), phase, message))

    node.create_subscription(String, '/bluerov2/manipulation_phase', on_phase, QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(PoseStamped, '/bluerov2/detected_object_pose', on_detection, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, '/bluerov2/target_pose_gt_stamped', lambda msg: truth.append(msg), qos_profile_sensor_data)
    try:
        with output.open('x', encoding='utf-8') as stream:
            deadline = time.monotonic() + 330
            next_status_check = 0.0
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.03)
                if phase in ('closing', 'contacts_confirmed'):
                    break
                now = time.monotonic()
                if now >= next_status_check:
                    next_status_check = now + .5
                    if trial_has_ended(output.parent / 'run.json'):
                        break
                if not detections or not truth:
                    continue
                received, received_phase, detection = detections[0]
                if time.monotonic() - received > 1.5:
                    detections.popleft()
                    discarded += 1
                    continue
                capture = stamp(detection)
                if stamp(truth[-1]) < capture:
                    continue
                times = [stamp(msg) for msg in truth]
                index = bisect_left(times, capture)
                best = min(range(max(0, index - 1), min(len(times), index + 1)), key=lambda i: abs(times[i] - capture))
                if abs(times[best] - capture) > 20_000_000:
                    detections.popleft()
                    discarded += 1
                    continue
                try:
                    transform = buffer.lookup_transform('world', detection.header.frame_id,
                                                        rclpy.time.Time.from_msg(detection.header.stamp))
                except TransformException:
                    continue
                estimate = xyz(do_transform_pose_stamped(detection, transform).pose.position)
                actual = xyz(truth[best].pose.position)
                row = {'capture_sim_ns': capture, 'truth_sim_ns': times[best], 'phase_at_receipt': received_phase,
                       'estimate_world_m': estimate, 'truth_world_m': actual, 'error_m': math.dist(estimate, actual)}
                rows.append(row)
                stream.write(json.dumps(row) + '\n')
                stream.flush()
                detections.popleft()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    errors = [row['error_m'] for row in rows]
    return {'samples': len(rows), 'discarded': discarded, 'unprocessed_at_stop': len(detections),
            'mean_error_m': statistics.mean(errors) if errors else None,
            'median_error_m': statistics.median(errors) if errors else None,
            'max_error_m': max(errors) if errors else None,
            'first_capture_sim_ns': rows[0]['capture_sim_ns'] if rows else None,
            'last_capture_sim_ns': rows[-1]['capture_sim_ns'] if rows else None,
            'by_phase': phase_metrics(rows)}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=Path)
    phase_arguments = parser.add_mutually_exclusive_group()
    phase_arguments.add_argument('--already-approaching', action='store_true')
    phase_arguments.add_argument('--initial-phase', choices=('approach_started', 'visual_lock_acquired'))
    parser.add_argument('--summarize-recorded-phases', action='store_true')
    args = parser.parse_args()
    if args.summarize_recorded_phases:
        rows = [json.loads(line) for line in (args.trial / 'camera_accuracy.jsonl').read_text().splitlines()]
        print(json.dumps(phase_metrics(rows), indent=2))
        raise SystemExit(0)
    initial_phase = args.initial_phase or ('approach_started' if args.already_approaching else 'pending')
    result = measure(args.trial / 'camera_accuracy.jsonl', initial_phase)
    with (args.trial / 'camera_accuracy.json').open('x', encoding='utf-8') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
    print(json.dumps(result), flush=True)
