from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        name='target_contact_diagnostic', output='screen',
        arguments=['/carry_sphere_test/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'],
        remappings=[('/carry_sphere_test/contacts', '/bluerov2/target_contacts')],
        parameters=[{'use_sim_time': True}],
    )])
