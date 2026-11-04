# Explicit experimental perception configuration

The stable, world and upload launch files now forward vision_projection_model, vision_sphere_radius_margin_px and vision_sphere_projection_scale to the visual detector. Defaults remain legacy, .5 px and 1.0. The existing vision_depth_scale applies to legacy; sphere_conic uses its own sphere projection scale. use_vision_target must be true to select camera detection instead of the truth-based target node.

## Clean-start procedure to validate next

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

These commands describe the next clean-start check, not a completed clean-start experiment. The three launch entry points passed --show-args parsing after this change. Existing completed trials 11/13/14 used a manually replaced candidate detector in the ongoing world; they do not validate these new launch paths at runtime. Do not infer a new placement result from launch argument inspection. Record independent release truth before any new mission, as in the archived trials.

The task now defaults to .35 rad jaw opening and .08 rad closing. Candidate projection is validated only for the current known 30 mm sphere and calibrated simulation camera; partial occlusion and real physical frictional grasp remain unresolved. Candidate changes remain on codex/perception-accuracy pending clean-start and repeated evaluation.
