"""Publish a constant ROS ocean current while recording bridge connectivity."""
import argparse
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Vector3
import rclpy


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--xyz', type=float, nargs=3, required=True)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
if not all(math.isfinite(value) for value in args.xyz):
    parser.error('Current velocity must be finite')

rclpy.init(args=[])
node = rclpy.create_node('integrated_ocean_current_publisher')
publisher = node.create_publisher(Vector3, '/current', 10)
message = Vector3(x=args.xyz[0], y=args.xyz[1], z=args.xyz[2])
try:
    deadline = time.monotonic() + 30
    while publisher.get_subscription_count() < 1:
        if time.monotonic() >= deadline:
            raise TimeoutError('ROS /current has no bridge subscriber')
        time.sleep(.1)
    with args.output.open('x', encoding='utf-8') as stream:
        next_log = 0.0
        disconnected_since = None
        while rclpy.ok():
            subscribers = publisher.get_subscription_count()
            now = time.monotonic()
            if subscribers < 1:
                disconnected_since = disconnected_since or now
                if now - disconnected_since > 2:
                    raise RuntimeError('ROS /current bridge subscription disappeared')
            else:
                disconnected_since = None
            publisher.publish(message)
            if now >= next_log:
                stream.write(json.dumps({'wall_unix_s': time.time(), 'xyz_mps': args.xyz,
                                         'ros_subscribers': subscribers}) + '\n')
                stream.flush()
                next_log = now + .5
            time.sleep(.1)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.shutdown()
