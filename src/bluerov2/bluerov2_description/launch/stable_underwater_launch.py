from simple_launch import SimpleLauncher


def generate_launch_description():
    sl = SimpleLauncher(use_sim_time=True)
    sl.declare_arg('gui', default_value=False)
    sl.declare_arg('use_hydro', default_value=False)
    sl.declare_arg('spawn_test_target', default_value=True)
    sl.declare_arg('use_vision_target', default_value=False)
    sl.declare_arg('vision_depth_scale', default_value=0.99)
    sl.declare_arg('vision_diameter_switch_px', default_value=45.0)

    sl.include(
        'bluerov2_description',
        'world_launch.py',
        launch_arguments={
            'gui': sl.arg('gui'),
            'spawn_test_target': sl.arg('spawn_test_target'),
            'use_vision_target': sl.arg('use_vision_target'),
            'vision_depth_scale': sl.arg('vision_depth_scale'),
            'vision_diameter_switch_px': sl.arg('vision_diameter_switch_px'),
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
