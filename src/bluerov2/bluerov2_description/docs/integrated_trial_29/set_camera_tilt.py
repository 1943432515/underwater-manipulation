"""Point the simulated camera down and verify the commanded tilt in joint feedback."""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64


def set_tilt(angle):
    rclpy.init(args=[])
    node = rclpy.create_node('camera_tilt_verifier')
    publisher = node.create_publisher(Float64, '/bluerov2/cmd_tilt', 10)
    observed = None

    def on_joints(message):
        nonlocal observed
        positions = dict(zip(message.name, message.position))
        if 'tilt' in positions:
            observed = (time.monotonic(), positions['tilt'])

    node.create_subscription(JointState, '/bluerov2/joint_states', on_joints, qos_profile_sensor_data)
    try:
        started = time.monotonic()
        next_command = started
        in_tolerance_since = None
        while time.monotonic() - started < 30.0:
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if now >= next_command and publisher.get_subscription_count() > 0:
                publisher.publish(Float64(data=angle))
                next_command = now + .2
            if observed is None or now - observed[0] > .3 or abs(observed[1] - angle) > .01:
                in_tolerance_since = None
                continue
            if in_tolerance_since is None:
                in_tolerance_since = now
            if now - in_tolerance_since >= .5:
                return {'status': 'verified', 'command_rad': angle, 'joint_feedback_rad': observed[1],
                        'elapsed_wall_s': now - started}
        raise TimeoutError(f'Camera tilt did not reach {angle:.3f} rad. Last joint feedback: {observed}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--angle', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not math.isfinite(args.angle) or abs(args.angle) > math.pi / 3:
        parser.error('Tilt must be within ±pi/3 rad')
    with args.output.open('x', encoding='utf-8') as stream:
        result = set_tilt(args.angle)
        json.dump(result, stream, indent=2)
        stream.write('\n')
    print(json.dumps(result), flush=True)
