# Integrated trial 23

Trial 23 used controller `15a99d8` with the trimmed hull, 0.147 rad camera tilt, target `(1.54, 0.10, -1.15)` m, 3 mm grasp alignment gate and 0.75 correction gain. Transit, camera-based reset, scene initialization and visual lock passed. The first plan-only final approach fit with 20.513 simulated seconds of planned duration. No generic planner retry was needed during this run.

The first corrective move reduced the predicted grasp error from 9.0 to 3.9 mm. The next fixed-roll IK candidate was rejected before dispatch because `carry_sphere_test` collided with `bluerov2/alpha5_rs1_139_link`. The controller then tried its bounded half step. MoveIt rejected that candidate for collision between `carry_sphere_test` and `bluerov2/alpha5_rs1_130_link`. These are candidate state collisions. Neither corrective candidate executed, and the task stopped with the jaws open before contact confirmation, transport, or release.

The next trial increases the existing jaw opening setpoint from 0.35 to 0.42 rad, within the modeled 0.50 rad limit. This setpoint applies to both opening before approach and opening for release. The test keeps the original 3 mm alignment gate and physical and planning collision checks. If placement is reached, changes to the release opening are a confound when attributing the final placement error to approach clearance alone.
