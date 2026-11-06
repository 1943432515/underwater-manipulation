from simple_launch import SimpleLauncher, GazeboBridge

sl = SimpleLauncher(use_sim_time = True)

sl.declare_arg('namespace', default_value='bluerov2')
sl.declare_arg('hull_cog_x', default_value=0.0)
sl.declare_arg('camera_noise_stddev', default_value=0.0)
sl.declare_arg('ground_truth',default_value=True)
sl.declare_arg('sliders',default_value=False)
sl.declare_arg('camera', True)
sl.declare_arg('gazebo_world_name', 'none')
sl.declare_arg('spawn_test_target', default_value=True)
sl.declare_arg('use_vision_target', default_value=False)
sl.declare_arg('vision_depth_scale', default_value=0.99)
sl.declare_arg('vision_diameter_switch_px', default_value=45.0)
sl.declare_arg('vision_projection_model', default_value='legacy')
sl.declare_arg('vision_sphere_radius_margin_px', default_value=0.5)
sl.declare_arg('vision_sphere_projection_scale', default_value=1.0)

# initial pose
sl.declare_gazebo_axes(x=1., y=0., z=-1., roll=0.,pitch=0., yaw=0.)


def launch_setup():
    
    ns = sl.arg('namespace')

    if sl.arg('gazebo_world_name') != 'none':
        GazeboBridge.set_world_name(sl.arg('gazebo_world_name'))
    
    # robot state publisher
    sl.include('bluerov2_description', 'state_publisher_launch.py',
               launch_arguments={'namespace': ns, 'use_sim_time': sl.sim_time,
                                 'hull_cog_x': sl.arg('hull_cog_x'),
                                 'camera_noise_stddev': sl.arg('camera_noise_stddev')})
               
    with sl.group(ns=ns):
                    
        # URDF spawner to Gazebo, defaults to relative robot_description topic
        sl.spawn_gz_model(ns, spawn_args = sl.gazebo_axes_args())

        # Arm motions use the standard FollowJointTrajectory action.
        arm_spawner = sl.node("controller_manager", "spawner",
                              arguments=["joint_trajectory_controller", "tcp_position_controller",
                                         "--controller-manager", "/controller_manager"],
                              output="screen")

        # ROS-Gz bridges
        bridges = []
        # Grasp commands are exposed to ROS as std_msgs/Empty topics.
        bridges.append(GazeboBridge(f"/{ns}/grasp_attach", "grasp_attach",
                                    "std_msgs/Empty", GazeboBridge.ros2gz,
                                    "gz.msgs.Empty"))
        bridges.append(GazeboBridge(f"/{ns}/grasp_detach", "grasp_detach",
                                    "std_msgs/Empty", GazeboBridge.ros2gz,
                                    "gz.msgs.Empty"))
        bridges.append(GazeboBridge(f"/{ns}/grasp_state", "grasp_state",
                                    "std_msgs/String", GazeboBridge.gz2ros,
                                    "gz.msgs.StringMsg"))
        gz_js_topic = GazeboBridge.model_prefix(ns) + '/joint_state'
        bridges.append(GazeboBridge(gz_js_topic, 'joint_states', 'sensor_msgs/JointState', GazeboBridge.gz2ros))
        
        # pose ground truth
        bridges.append(GazeboBridge(f'/model/{ns}/pose',
                                     'pose_gt', 'geometry_msgs/Pose', GazeboBridge.gz2ros))
        bridges.append(GazeboBridge('/model/carry_sphere_test/pose',
                                     'target_pose_gt', 'geometry_msgs/Pose', GazeboBridge.gz2ros))
        
        # ground truth if requested
        if sl.arg('ground_truth'):
            bridges.append(GazeboBridge(f'/model/{ns}/odometry',
                                     'odom', 'nav_msgs/Odometry', GazeboBridge.gz2ros,
                                     'gz.msgs.Odometry'))
            sl.node('localization_msgs_tools','pose_to_tf',parameters={'child_frame': ns + '/base_link'},
                    output='screen')
        else:
            # otherwise publish ground truth as another link to get, well, ground truth
            sl.node('localization_msgs_tools','pose_to_tf',parameters={'child_frame': ns+'/base_link_gt'})

        # imu
        for imu in ('mpu', 'lsm'):
            bridges.append(GazeboBridge(f'{ns}/{imu}',
                          imu, 'sensor_msgs/Imu', GazeboBridge.gz2ros))

        # sonar (as laser scan for now...)
        bridges.append(GazeboBridge(f'{ns}/sonar', 'sonar', 'sensor_msgs/LaserScan', GazeboBridge.gz2ros))
        bridges.append(GazeboBridge(f'{ns}/sonar/points', 'cloud', 'sensor_msgs/PointCloud2', GazeboBridge.gz2ros))

        # camera
        if sl.arg('camera'):
            bridges.append(GazeboBridge(f'{ns}/image', 'image', 'sensor_msgs/Image', GazeboBridge.gz2ros))
        
        # tilt control
        bridges.append(GazeboBridge(f'/model/{ns}/joint/tilt/0/cmd_pos',
                                     'cmd_tilt', 'std_msgs/Float64', GazeboBridge.ros2gz))
        # Gripper jaw positions are controlled directly by Gazebo's joint PID systems.
        bridges.append(GazeboBridge(f'/model/{ns}/alpha5_rs1_130_joint/0/cmd_pos',
                                     'cmd_gripper_left', 'std_msgs/Float64', GazeboBridge.ros2gz))
        bridges.append(GazeboBridge(f'/model/{ns}/alpha5_rs1_139_joint/0/cmd_pos',
                                     'cmd_gripper_right', 'std_msgs/Float64', GazeboBridge.ros2gz))
        
        # thrusters
        for thr in range(1, 7):
            thruster = f'thruster{thr}'
            gz_thr_topic = f'/{ns}/{thruster}/cmd'
            bridges.append(GazeboBridge(gz_thr_topic, f'cmd_{thruster}', 'std_msgs/Float64', GazeboBridge.ros2gz))

        sl.create_gz_bridge(bridges)
        sl.node(
            'ros_gz_bridge',
            'parameter_bridge',
            arguments=[
                f'/world/ocean/set_pose@ros_gz_interfaces/srv/SetEntityPose',
                f'/world/ocean/remove@ros_gz_interfaces/srv/DeleteEntity',
                f'/world/ocean/create@ros_gz_interfaces/srv/SpawnEntity',
            ],
            output='screen',
        )
        if sl.arg('spawn_test_target'):
            sl.node(
                'ros_gz_sim',
                'create',
                arguments=[
                    '-world', 'ocean',
                    '-file', sl.find('bluerov2_description', 'model.sdf', 'models/carry_sphere_test'),
                    '-name', 'carry_sphere_test',
                    '-x', '1.35',
                    '-y', '0.30',
                    '-z', '-1.30',
                ],
                output='screen',
            )
        sl.node(
            "bluerov2_description",
            "grasp_manager.py",
            parameters=[{
                "reset_target_after_startup_detach": sl.arg('spawn_test_target'),
                "release_on_startup": sl.arg('spawn_test_target'),
                "target_model_sdf": sl.find(
                    'bluerov2_description', 'model.sdf', 'models/carry_sphere_test'
                ),
                "world_name": "ocean",
                "startup_target_pose": [1.35, 0.30, -1.30, 0.0, 0.0, 0.0, 1.0],
            }],
            output="screen",
        )
        sl.node("bluerov2_description", "target_scene_object.py", output="screen")
        with sl.group(unless_arg='use_vision_target'):
            sl.node("bluerov2_description", "gazebo_target_pose.py", output="screen")
        with sl.group(if_arg='use_vision_target'):
            sl.node(
                "bluerov2_description",
                "visual_target_detector.py",
                parameters={
                    'depth_scale': sl.arg('vision_depth_scale'),
                    'diameter_switch_px': sl.arg('vision_diameter_switch_px'),
                    'projection_model': sl.arg('vision_projection_model'),
                    'sphere_radius_margin_px': sl.arg('vision_sphere_radius_margin_px'),
                    'sphere_projection_scale': sl.arg('vision_sphere_projection_scale'),
                },
                output="screen",
            )

        if sl.arg('sliders'):
            sl.node('slider_publisher', arguments=[sl.find('bluerov2_description', 'manual.yaml')])
    
    return sl.launch_description()


generate_launch_description = sl.launch_description(launch_setup)
