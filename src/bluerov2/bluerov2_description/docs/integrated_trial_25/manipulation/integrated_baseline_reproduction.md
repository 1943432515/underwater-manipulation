# Reproduce the underwater pick-and-place baseline

The evaluated simulation runs under ROS 2 Jazzy and Gazebo Harmonic in WSL2. It combines the trimmed BlueROV2, the Reach Alpha 5, camera-based sphere localization, MoveIt planning and a physical contact grasp. The integrated runner starts its own ROS domain and Gazebo partition, verifies an unloaded staging-and-return maneuver, sets camera tilt, and then starts the manipulation mission.

## Run a trial

Build the workspace containing the robot packages and source the Jazzy and workspace setup files. Use the Python runner and its adjacent helper scripts from an integrated trial archive. Pass the source package directory explicitly if the runner is outside that package.

```bash
source /opt/ros/jazzy/setup.bash
source ~/underwater_ws/install/setup.bash
mkdir -p ~/underwater_eval
python3 run_vehicle_trim_fixture.py \
  --package ~/underwater_ws/src/bluerov2/bluerov2_description \
  --output-dir ~/underwater_eval/target_y_010 \
  --ros-domain-id 181 --partition thesis_trim_y010 \
  --revision 15a99d8 --target-world-xyz 1.54 0.10 -1.15 \
  --camera-tilt 0.147 --grasp-correction-gain 0.75 --jaw-open-angle 0.42
```

Use a fresh output directory and a ROS domain and Gazebo partition free of other simulation processes. The `--revision` label records provenance. The runner also hashes the mission script it actually invokes. The successful trial used a hull center-of-gravity offset of −0.0135 m, a 0.147 rad camera tilt, a 0.42 rad jaw opening, and a 0.08 rad closing setpoint. The placement goal in the vehicle base frame is `(0.55, 0.20, -0.12)` m. Check out the named controller revision to reproduce the frozen comparison.

## Interpret the result

- `transit.json` records the commanded 100 mm staging separation and the vehicle's measured position and attitude at both stops. Each stop requires two simulated seconds within 15 mm and 5 degrees.
- `manipulation/run.json` records the mission outcome, configuration and wall time. The controller keeps the 3 mm grasp and pre-release alignment gates and requires observed bilateral contact.
- `manipulation/camera_accuracy.json` summarizes source-time matched camera estimates and Gazebo target truth. The phase-level counts describe the detections that were observed and matched.
- `analysis.json` combines the transit, worksite hold, camera lock and release checks. The release check uses an independent two-wall-second window and a 6 mm threshold. The supplementary contact analysis uses simulated time.
- `summarize_integrated_batch.py` compares completed runs by controller and configuration. Raw archived traces must be extracted into each run directory for the independent phase and image-coverage checks. MoveIt candidate rejection events and actual target contact are reported separately.

The 0.42 rad setpoint applies to opening both before approach and at release. The vehicle trial uses calm water, a known 30 mm sphere and a configured camera. Each tested target position and repeat belongs in the batch results, including failed attempts.
