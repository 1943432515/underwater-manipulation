# Integrated trial 49: collision-proxy model and complete trajectory evidence

This is the first end-to-end Gazebo run after enabling the external-component collision proxies in the MoveIt BlueROV2 description. It used Git revision `23fbe3879b283f4037c11979f700132153c06a85`, the independent ROS 2 install, and `run_integrated_with_trajectory_evidence.py`. The launcher ran a new headless world, verified vehicle transit, then completed the camera-driven physical-contact task and shut down its simulation processes.

The target was world `(1.54, 0.05, -1.15)` m. Camera tilt was 0.147 rad, jaw opening 0.42 rad, and grasp correction gain 0.75. Camera noise and water current were zero. `configuration.json` records the exact launch commands and ROS domain/partition. `manipulation/motion_evidence_manifest.json` records the actual Git revision, clean tracked worktree, effective ROS package prefixes, and hashes of key model and planning files. The MoveIt launch file sets `planning_collision_proxies=true`; the simulator model itself uses the normal collision geometry.

## Outcome

- `analysis.json` reports `integrated_pass=true`: both transit legs, worksite hold, camera/visual lock, physical-contact transport, final scene and release checks passed.
- Maximum worksite position error was 0.515 mm. Camera target-position error was 1.015 mm median and 2.842 mm maximum over 848 paired samples.
- The transport recorder observed 14,918 bilateral contact samples and zero fixed Gazebo attachment events.
- The target-center error at two wall seconds after release was 2.511 mm; the maximum in that window was 2.760 mm, below the 6 mm threshold. The largest truth-sample gap was 79.1 ms, below the 150 ms coverage threshold.
- The physical mission took 230.41 wall seconds. `manipulation/run.json` reports `workflow_completed` and successful reset, mission, observer and scene-audit exit codes.

## MoveIt record

`manipulation/motion_trajectories.jsonl` preserves full requests, planning scenes, results and trajectories. There were seven MoveGroup attempts and three explicit ExecuteTrajectory attempts. All seven request/result pairs and all three execution pairs were recorded. Six MoveGroup attempts succeeded. The first `grasp` attempt returned error `99999`; the bounded retry succeeded. The successful planned trajectory waypoint counts were: pregrasp 623, grasp 194, grasp alignment 19 and 12, place 138, place contact correction 12. All three explicit grasp/alignment executions succeeded. The successful moving placement request contained the attached target sphere in its planning scene.

This one trial establishes that the new MoveIt model can complete this fixed-condition end-to-end task. It does not estimate repeatability under the new model or behavior at other target locations/noise/current settings. Those need separate runs.

## Offline replay of the actual plans

`probe_recorded_trajectories.py` starts a standalone MoveIt scene and restores each successful request's recorded world objects, attached objects and collision permissions. It explicitly removes world objects that are absent from the next scene, then reads the scene back before testing. This matters at placement: the target is attached to the arm and no longer exists as a world object. Leaving the old world copy in place produced 51 artificial `carry_sphere_test` versus `carry_sphere_test` collisions in an initial probe; the scene readback identified that replay error.

With matching scenes, [the replay summary](recorded_trajectory_probe.json) reports **998/998 planned waypoints** and **992/992 adjacent joint-space midpoints valid** across all six successful plans. The placement scene had the attached target and no world target. The probe uses the current MoveIt collision model and the exact archived planned joint states. Discrete waypoint and midpoint checks cannot prove continuous collision clearance or substitute for the Gazebo contact evidence. The failed first grasp attempt was not counted as a successful trajectory.


`raw_records.zip` contains all 466 original output files, including contact traces, camera images, service logs and the trajectory JSONL. `hashes.json` lists every source file's SHA-256 and size and the archive SHA-256. The original uncompressed output remains in the Windows workspace `output/integrated_proxy_trajectory_01`.
