from simple_launch import SimpleLauncher, GazeboBridge


def generate_launch_description():
    
    sl = SimpleLauncher()
    sl.declare_arg('gui', default_value=True)
    sl.declare_arg('spawn', default_value=True)
    sl.declare_arg('spawn_test_target', default_value=True)
    sl.declare_arg('use_vision_target', default_value=False)
    sl.declare_arg('vision_depth_scale', default_value=0.99)
    sl.declare_arg('vision_diameter_switch_px', default_value=45.0)

    with sl.group(if_arg='gui'):
        sl.gz_launch(sl.find('bluerov2_description', 'demo_world.sdf'), "--physics-engine gz-physics-dartsim-plugin -r")
        
    with sl.group(unless_arg='gui'):
        sl.gz_launch(sl.find('bluerov2_description', 'demo_world.sdf'), "--physics-engine gz-physics-dartsim-plugin -r -s")

    bridges = [GazeboBridge.clock(),
               GazeboBridge('/ocean_current', '/current', 'geometry_msgs/Vector3',
                            GazeboBridge.ros2gz)]
        
    sl.create_gz_bridge(bridges)

    with sl.group(if_arg='spawn'):
        sl.include(
            'bluerov2_description',
            'upload_bluerov2_launch.py',
            launch_arguments={
                'spawn_test_target': sl.arg('spawn_test_target'),
                'use_vision_target': sl.arg('use_vision_target'),
                'vision_depth_scale': sl.arg('vision_depth_scale'),
                'vision_diameter_switch_px': sl.arg('vision_diameter_switch_px'),
            },
        )
        
    return sl.launch_description()
