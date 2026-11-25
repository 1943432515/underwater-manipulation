# First sinusoidal-current pick-and-place trial — 2026-11-26

Source revision: `7dd0566b533838d5393fd1ffb49721feac5f7adb` (`codex/time-varying-current`). Full machine-readable evidence remains at `/home/qx012/time_varying_current_trial01` on WSL.

## Conditions

- Headless Gazebo, target world position `(1.54, 0.12, -1.15)` m, visual worksite selection.
- Camera Gaussian noise standard deviation `0.12` in Gazebo normalized pixel units.
- World +Y current: `0.10 + 0.05 sin(2π × 0.1 × t)` m/s, with `t` from `/clock`.
- Existing physical-contact controller, grasp correction gain `0.75`, jaw opening `0.42` rad.

## Result

- Overall task: **failed**, 0/1; no jaw closure, transport or placement.
- Transit and visual worksite selection passed. Pregrasp and grasp trajectories executed; visual lock was acquired.
- At the grasp pose, estimated alignment error was 13.9 mm. Three position corrections reduced it to approximately 3.0 mm, still outside the strict 3 mm grasp tolerance. The controller refused to close the jaws.
- Current delivery passed: 415 log samples, one ROS subscriber throughout, observed +Y range approximately 0.050–0.150 m/s over 96.2 s of simulation time.
- Observed maximum vehicle position error was 5.34 mm and attitude error 2.22°. The full hold-coverage check was false because the task ended before later phases.
- The original evaluation path raised an exception on missing `scene_audit.json` after this early failure. The evaluator was subsequently changed to record a failed marker check instead.

This is one trial and does not estimate success probability. It demonstrates that changing current reaches the simulation and exposes a grasp-alignment failure under these combined conditions. Next, repeat matched trials with constant and varying current using the same target and noise; compare grasp alignment, failure stage, vehicle error and placement error. Investigate how residual alignment estimates respond to moving current before changing the 3 mm safety gate.
