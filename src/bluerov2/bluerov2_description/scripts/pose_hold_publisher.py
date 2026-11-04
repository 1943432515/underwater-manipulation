#!/usr/bin/env python3
import copy
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class PoseAndArmHold(Node):
    def __init__(self):
        super().__init__("pose_and_arm_hold")
        self.declare_parameter("arm_positions", [0.0, 3.0, -1.57, 0.0])
        self.declare_parameter("arm_trajectory_duration", 10.0)
        self.declare_parameter("jaw_angle", 0.0)
        self.declare_parameter("pose_offset_xyz", [0.0, 0.0, 0.0])
        self.arm_positions = list(self.get_parameter("arm_positions").value)
        self.arm_trajectory_duration = float(
            self.get_parameter("arm_trajectory_duration").value
        )
        if not math.isfinite(self.arm_trajectory_duration) or self.arm_trajectory_duration <= 0.0:
            raise ValueError("arm_trajectory_duration must be positive and finite")
        self.jaw_angle = float(self.get_parameter("jaw_angle").value)
        self.pose_offset_xyz = list(self.get_parameter("pose_offset_xyz").value)
        self.spawn_pose = None
        self.last_arm_goal = None
        self.arm_goal_in_flight = False
        self.arm_retry_after = 0.0
        self.add_on_set_parameters_callback(self.on_parameters)
        self.pose_target = None
        self.pose_pub = self.create_publisher(PoseStamped, "cmd_pose", 10)
        self.arm_action = ActionClient(
            self,
            FollowJointTrajectory,
            "/joint_trajectory_controller/follow_joint_trajectory",
        )
        self.tcp_pub = self.create_publisher(
            Float64MultiArray, "/tcp_position_controller/commands", 10
        )
        self.left_jaw_pub = self.create_publisher(Float64, "cmd_gripper_left", 10)
        self.right_jaw_pub = self.create_publisher(Float64, "cmd_gripper_right", 10)
        self.odom_sub = self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.timer = self.create_timer(0.05, self.publish_targets)

    def on_parameters(self, params):
        for param in params:
            if param.name == "arm_positions":
                if len(param.value) != 4 or not all(math.isfinite(v) for v in param.value):
                    return SetParametersResult(
                        successful=False, reason="arm_positions must contain 4 finite values"
                    )
                self.arm_positions = list(param.value)
                # An explicit reset must resend even if MoveIt moved the arm
                # since the last identical hold goal was completed.
                self.last_arm_goal = None
            elif param.name == "arm_trajectory_duration":
                duration = float(param.value)
                if not math.isfinite(duration) or duration <= 0.0:
                    return SetParametersResult(
                        successful=False, reason="arm_trajectory_duration must be positive and finite"
                    )
                self.arm_trajectory_duration = duration
            elif param.name == "jaw_angle":
                angle = float(param.value)
                if not math.isfinite(angle) or not 0.0 <= angle <= 0.5:
                    return SetParametersResult(
                        successful=False, reason="jaw_angle must be between 0.0 and 0.5 radians"
                    )
                self.jaw_angle = angle
            elif param.name == "pose_offset_xyz":
                offset = list(param.value)
                if len(offset) != 3 or not all(math.isfinite(v) for v in offset):
                    return SetParametersResult(
                        successful=False, reason="pose_offset_xyz must contain 3 finite values"
                    )
                self.pose_offset_xyz = offset
                self.update_pose_target()
        return SetParametersResult(successful=True)

    def on_odom(self, msg):
        if self.spawn_pose is None:
            self.spawn_pose = copy.deepcopy(msg.pose.pose)
            self.update_pose_target()
            p = self.pose_target.position
            self.get_logger().info(
                f"Holding spawn pose x={p.x:.3f}, y={p.y:.3f}, z={p.z:.3f}"
            )

    def update_pose_target(self):
        if self.spawn_pose is None:
            return
        self.pose_target = copy.deepcopy(self.spawn_pose)
        self.pose_target.position.x += self.pose_offset_xyz[0]
        self.pose_target.position.y += self.pose_offset_xyz[1]
        self.pose_target.position.z += self.pose_offset_xyz[2]

    def send_arm_goal(self):
        if self.arm_goal_in_flight or not self.arm_action.server_is_ready():
            return
        if time.monotonic() < self.arm_retry_after:
            return
        target = list(self.arm_positions)
        if self.last_arm_goal == target:
            return

        trajectory = JointTrajectory()
        trajectory.header.stamp = self.get_clock().now().to_msg()
        trajectory.joint_names = [
            "bluerov2/alpha5_axis_b",
            "bluerov2/alpha5_axis_c",
            "bluerov2/alpha5_axis_d",
            "bluerov2/alpha5_axis_e",
        ]
        point = JointTrajectoryPoint()
        point.positions = target
        whole_seconds = int(self.arm_trajectory_duration)
        point.time_from_start = Duration(
            sec=whole_seconds,
            nanosec=int((self.arm_trajectory_duration - whole_seconds) * 1e9),
        )
        trajectory.points = [point]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = trajectory

        self.arm_goal_in_flight = True
        self.last_arm_goal = target
        self.arm_action.send_goal_async(goal).add_done_callback(self.on_arm_goal_response)

    def on_arm_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error("Initial arm trajectory was rejected; retrying shortly")
            self.arm_goal_in_flight = False
            self.last_arm_goal = None
            self.arm_retry_after = time.monotonic() + 1.0
            return
        handle.get_result_async().add_done_callback(self.on_arm_goal_result)

    def on_arm_goal_result(self, future):
        result = future.result()
        self.arm_goal_in_flight = False
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Arm reached its hold target")
        elif result.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info("Arm hold trajectory was preempted by a newer trajectory")
        else:
            self.get_logger().warning(
                f"Arm trajectory ended with action status {result.status}"
            )

    def publish_targets(self):
        self.send_arm_goal()
        self.tcp_pub.publish(Float64MultiArray(data=[self.jaw_angle / 51.0]))
        self.left_jaw_pub.publish(Float64(data=self.jaw_angle))
        self.right_jaw_pub.publish(Float64(data=self.jaw_angle))
        if self.pose_target is None:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "world"
        msg.pose = self.pose_target
        self.pose_pub.publish(msg)


def main():
    rclpy.init()
    node = PoseAndArmHold()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
