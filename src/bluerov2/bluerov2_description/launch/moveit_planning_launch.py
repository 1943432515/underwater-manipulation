from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("bluerov2", package_name="bluerov2_description")
        .robot_description(
            file_path="urdf/bluerov2.xacro",
            mappings={"namespace": "bluerov2", "simulation": "true", "use_sim": "true",
                      "planning_collision_proxies": "true"},
        )
        .robot_description_semantic(file_path="config/moveit/bluerov2.srdf")
        .robot_description_kinematics(file_path="config/moveit/kinematics.yaml")
        .joint_limits(file_path="config/moveit/joint_limits.yaml")
        .trajectory_execution(
            file_path="config/moveit/moveit_controllers.yaml",
            moveit_manage_controllers=False,
        )
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .planning_scene_monitor(
            publish_planning_scene=True,
            publish_geometry_updates=True,
            publish_state_updates=True,
            publish_transforms_updates=True,
        )
        .to_moveit_configs()
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}],
        remappings=[("/joint_states", "/bluerov2/joint_states")],
    )
    return LaunchDescription([move_group])
