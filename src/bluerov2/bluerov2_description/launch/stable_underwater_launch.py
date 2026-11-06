from simple_launch import SimpleLauncher


def generate_launch_description():
    sl = SimpleLauncher(use_sim_time=True)
    sl.declare_arg('gui', default_value=False)
    sl.declare_arg('hull_cog_x', default_value=0.0)
    sl.declare_arg('camera_noise_stddev', default_value=0.0)
    sl.declare_arg('use_hydro', default_value=False)
    sl.declare_arg('spawn_test_target', default_value=True)
    sl.declare_arg('use_vision_target', default_value=False)
    sl.declare_arg('vision_depth_scale', default_value=0.99)
    sl.declare_arg('vision_diameter_switch_px', default_value=45.0)
    sl.declare_arg('vision_projection_model', default_value='legacy')
    sl.declare_arg('vision_sphere_radius_margin_px', default_value=0.5)
    sl.declare_arg('vision_sphere_projection_scale', default_value=1.0)

    sl.include(
        'bluerov2_description',
        'world_launch.py',
        launch_arguments={
            'gui': sl.arg('gui'),
            'spawn_test_target': sl.arg('spawn_test_target'),
            'hull_cog_x': sl.arg('hull_cog_x'),
            'camera_noise_stddev': sl.arg('camera_noise_stddev'),
            'use_vision_target': sl.arg('use_vision_target'),
            'vision_depth_scale': sl.arg('vision_depth_scale'),
            'vision_diameter_switch_px': sl.arg('vision_diameter_switch_px'),
            'vision_projection_model': sl.arg('vision_projection_model'),
            'vision_sphere_radius_margin_px': sl.arg('vision_sphere_radius_margin_px'),
            'vision_sphere_projection_scale': sl.arg('vision_sphere_projection_scale'),
        },
    )
    with sl.group(ns='bluerov2'):
        sl.node(
            'auv_control',
            'cascaded_pid',
            parameters=[
                sl.find('bluerov2_control', 'cascaded_pid.yaml'),
                {'use_hydro': sl.arg('use_hydro')},
            ],
            output='screen',
        )
        sl.node(
            'bluerov2_description',
            'pose_hold_publisher.py',
            output='screen',
        )

    return sl.launch_description()
