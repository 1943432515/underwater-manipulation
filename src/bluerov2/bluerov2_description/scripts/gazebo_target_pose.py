#!/usr/bin/env python3
"""Publish throttled Gazebo target ground truth for planning-scene updates."""

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.node import Node


class GazeboTargetPose(Node):
    def __init__(self):
        super().__init__("gazebo_target_pose")
        self.declare_parameter("publish_rate", 10.0)
        rate = float(self.get_parameter("publish_rate").value)
        if rate <= 0.0:
            raise ValueError("publish_rate must be positive")
        self.latest_pose = None
        self.pose_sub = self.create_subscription(
            Pose, "target_pose_gt", self.on_pose, 1
        )
        self.pose_pub = self.create_publisher(
            PoseStamped, "detected_object_pose", 10
        )
        self.timer = self.create_timer(1.0 / rate, self.publish_latest)
        self.get_logger().info(
            f"Publishing Gazebo target ground truth at {rate:.1f} Hz"
        )

    def on_pose(self, pose):
        self.latest_pose = pose

    def publish_latest(self):
        if self.latest_pose is None:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose = self.latest_pose
        self.pose_pub.publish(msg)


def main():
    rclpy.init()
    node = GazeboTargetPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
