from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="target_truth_stamped_diagnostic",
            arguments=["/model/carry_sphere_test/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose"],
            remappings=[("/model/carry_sphere_test/pose", "/bluerov2/target_pose_gt_stamped")],
            output="screen",
        )
    ])
