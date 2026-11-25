"""Publish a reproducible ocean current and record bridge connectivity."""
import argparse
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Vector3
from rosgraph_msgs.msg import Clock
import rclpy


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--xyz', type=float, nargs=3, required=True)
parser.add_argument('--profile', choices=('constant', 'sine'), default='constant')
parser.add_argument('--amplitude-xyz', type=float, nargs=3, default=(0.0, 0.0, 0.0))
parser.add_argument('--frequency-hz', type=float, default=0.1)
parser.add_argument('--phase-rad', type=float, default=0.0)
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
if not all(math.isfinite(value) for value in (*args.xyz, *args.amplitude_xyz, args.frequency_hz, args.phase_rad)):
    parser.error('Current profile parameters must be finite')
if args.profile == 'sine' and (args.frequency_hz <= 0 or not any(args.amplitude_xyz)):
    parser.error('Sine current requires positive frequency and nonzero amplitude')
if args.profile == 'constant' and any(args.amplitude_xyz):
    parser.error('Amplitude requires --profile sine')
if any(abs(base) + abs(amplitude) > 1 for base, amplitude in zip(args.xyz, args.amplitude_xyz)):
    parser.error('Current components must remain within 1 m/s')


def velocity_at(elapsed_s):
    if args.profile == 'constant':
        return tuple(args.xyz)
    wave = math.sin(math.tau * args.frequency_hz * elapsed_s + args.phase_rad)
    return tuple(base + amplitude * wave for base, amplitude in zip(args.xyz, args.amplitude_xyz))

rclpy.init(args=[])
node = rclpy.create_node('integrated_ocean_current_publisher')
publisher = node.create_publisher(Vector3, '/current', 10)
clock_ns = None


def receive_clock(message):
    global clock_ns
    clock_ns = message.clock.sec * 1_000_000_000 + message.clock.nanosec


node.create_subscription(Clock, '/clock', receive_clock, 10)
try:
    deadline = time.monotonic() + 30
    while publisher.get_subscription_count() < 1 or clock_ns is None:
        if time.monotonic() >= deadline:
            raise TimeoutError('ROS /current bridge or /clock is unavailable')
        rclpy.spin_once(node, timeout_sec=.1)
    with args.output.open('x', encoding='utf-8') as stream:
        next_log = 0.0
        disconnected_since = None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
            subscribers = publisher.get_subscription_count()
            now = time.monotonic()
            if subscribers < 1:
                disconnected_since = disconnected_since or now
                if now - disconnected_since > 2:
                    raise RuntimeError('ROS /current bridge subscription disappeared')
            else:
                disconnected_since = None
            sim_time_s = clock_ns / 1_000_000_000
            xyz = velocity_at(sim_time_s)
            message = Vector3(x=xyz[0], y=xyz[1], z=xyz[2])
            publisher.publish(message)
            if now >= next_log:
                stream.write(json.dumps({'wall_unix_s': time.time(), 'sim_time_s': sim_time_s,
                                         'xyz_mps': xyz, 'profile': args.profile,
                                         'ros_subscribers': subscribers}) + '\n')
                stream.flush()
                next_log = now + .5
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.shutdown()
