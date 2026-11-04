#!/usr/bin/env python3
"""Open the BlueROV2-mounted Alpha 5 after its Gazebo controller is ready."""
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class OpenAlpha5(Node):
    def __init__(self):
        super().__init__("open_alpha5")
        self.command = self.create_publisher(
            Float64MultiArray, "/forward_position_controller/commands", 10
        )
        self.create_subscription(
            JointState, "/bluerov2/joint_states", self.on_joint_state, 10
        )
        self.axis_c = None
        self.axis_d = None
        self.sample_counter = 0

    def on_joint_state(self, msg):
        positions = dict(zip(msg.name, msg.position))
        self.axis_c = positions.get("bluerov2/alpha5_axis_c")
        self.axis_d = positions.get("bluerov2/alpha5_axis_d")
        self.sample_counter += 1


def main():
    rclpy.init()
    node = OpenAlpha5()
    deadline = time.monotonic() + 35.0
    last_publish = 0.0
    first_publish = None
    last_sample = 0
    stable_samples = 0
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if node.command.get_subscription_count() and now - last_publish >= 0.25:
                node.command.publish(Float64MultiArray(data=[0.0, 3.0, -1.57, 0.0]))
                last_publish = now
                if first_publish is None:
                    first_publish = now
            if first_publish is not None and now - first_publish >= 10.0:
                if node.sample_counter != last_sample:
                    last_sample = node.sample_counter
                    if node.axis_c is not None and node.axis_d is not None and abs(node.axis_c - 3.0) < 0.05 and abs(node.axis_d + 1.57) < 0.05:
                        stable_samples += 1
                    else:
                        stable_samples = 0
                    if stable_samples >= 5:
                        node.get_logger().info("Alpha 5 unfolded and stable: axis_c=3.0, axis_d=-1.57")
                        return 0
        node.get_logger().error("Timed out waiting for the Alpha 5 to unfold")
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
