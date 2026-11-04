# Explicit experimental perception configuration

The stable, world and upload launch files now forward vision_projection_model, vision_sphere_radius_margin_px and vision_sphere_projection_scale to the visual detector. Defaults remain legacy, .5 px and 1.0. The existing vision_depth_scale applies to legacy; sphere_conic uses its own sphere projection scale. use_vision_target must be true to select camera detection instead of the truth-based target node.

## Clean-start procedure

Use a separate ROS domain and Gazebo partition from any running simulation. Apply the same environment in every terminal:

```bash
source /opt/ros/jazzy/setup.bash
source ~/underwater_ws/install/setup.bash
export ROS_DOMAIN_ID=168
export GZ_PARTITION=candidate_clean_repro
```

Terminal 1:

```bash
ros2 launch bluerov2_description stable_underwater_launch.py gui:=false use_vision_target:=true vision_projection_model:=sphere_conic vision_sphere_radius_margin_px:=0.5 vision_sphere_projection_scale:=1.0
```

Terminal 2:

```bash
ros2 launch bluerov2_description moveit_planning_launch.py
```

After controllers, TF and MoveIt are ready, terminal 3:

```bash
ros2 param get /bluerov2/visual_target_detector projection_model
ros2 param get /bluerov2/visual_target_detector sphere_radius_margin_px
ros2 param get /bluerov2/visual_target_detector sphere_projection_scale
ros2 run bluerov2_description reset_pick_place_trial.py --ros-args -p 'target_world_xyz:=[1.54, 0.05, -1.15]'
ros2 run bluerov2_description autonomous_pick_place.py --ros-args -p ik_wrist_roll_seed:=1.57079632679
```

Trial 15 validated this normal launch path in a new domain/partition: actual detector parameters were queried directly, controllers were active, reset and full camera-driven mission completed. Independent release error was 2.259 mm and about 2 s later 2.205 mm. See candidate_trial_15 for raw startup/runtime evidence. This is one clean-start reproduction; repeated and physical-grasp verification remain pending. Earlier trials 11/13/14 used a manually replaced detector. Record independent release truth before every evaluated mission. If ROS CLI reports an absent node despite an active process, use `ros2 param dump /bluerov2/visual_target_detector --no-daemon --spin-time 3`.

The task now defaults to .35 rad jaw opening and .08 rad closing. Candidate projection is validated only for the current known 30 mm sphere and calibrated simulation camera; partial occlusion and real physical frictional grasp remain unresolved. Candidate changes remain on codex/perception-accuracy pending clean-start and repeated evaluation.
