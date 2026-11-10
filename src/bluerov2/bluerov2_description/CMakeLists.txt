cmake_minimum_required(VERSION 3.5)
project(bluerov2_description)

find_package(ament_cmake REQUIRED)

ament_environment_hooks("hooks/resource_paths.dsv.in")
install(DIRECTORY config launch meshes models urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/open_alpha5.py
  scripts/pose_hold_publisher.py
  scripts/grasp_manager.py
  scripts/target_scene_object.py
  scripts/gazebo_target_pose.py
  scripts/visual_target_detector.py
  scripts/reset_pick_place_trial.py
  scripts/record_pick_place_truth.py
  scripts/summarize_pick_place_trial.py
  scripts/run_frozen_evaluation.py
  scripts/audit_detection_sync.py
  scripts/compare_sphere_projection.py
  scripts/record_approach_trace.py
  scripts/audit_jaw_tip_gap.py
  scripts/audit_release.py
  scripts/autonomous_pick_place.py
  DESTINATION lib/${PROJECT_NAME})

install(FILES scripts/sphere_projection.py scripts/contact_confirmation.py DESTINATION lib/${PROJECT_NAME})

ament_package()
