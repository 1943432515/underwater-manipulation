# Placement correction slip fixture

This controlled diagnostic reused the `6f3e478` simulation after opening the jaws and restoring perception ownership following trial 14. It spawned the sphere at the first correction's measured wrist-relative offset from trial 13 or 14, then closed the physical jaws and verified bilateral contact. Both conditions used the same starting joint positions and the same four-simulated-second, single-segment command to the endpoint of trial 14's first correction. The endpoints were selected from the passive joint trace. Runs alternated in the order 13, 14, 14, 13. The target truth and wrist transform were evaluated at matching simulation stamps.

| Offset source | Stationary shift (mm) | Shift across motion and settling (mm) |
| --- | ---: | ---: |
| Trial 13 | 0.0154, 0.0159 | 2.302, 2.319 |
| Trial 14 | 0.0164, 0.0167 | 0.893, 0.894 |

All four runs verified bilateral contact. The recorded motion and settling windows contained 3,573–3,612 distinct bilateral contact stamps each. The maximum gap ranged from 11 to 25 simulated milliseconds. The recorder observed zero fixed attachment events. These are relative shifts under load and are separate from post-release placement error.

Changing the spawn offset changed the measured slip under this one command. The trial 14 offset produced less slip than the trial 13 offset in this fixture, although trial 14 had the larger correction slip in the full task. The offset alone did not reproduce the 6.73 mm shift in trial 14. The fixture reclosed around a respawned sphere and replayed endpoints with a single segment, so the preload, transport history and exact MoveIt trajectory may all differ. A time-parameterized replay of the measured trajectory would help separate trajectory effects from the effect of reclosing the jaws.

Three setup attempts stopped before the first motion completed due to TF timing or a script variable collision. Their summaries are included as diagnostics and are excluded from the table. In `summary.json`, the inherited fields `joints_after_close`, `target_after_close`, and `contact_pairs_during_close` were filled after motion and include it. The timed `after_close`, `before_motion` and `after_motion` objects are the measurement source.

Extract `trace.zip` beside `summary.json` to run `python3 summarize_placement_slip_fixture.py .`. Re-running the fixture also requires the two source trials' `placement_motion.json` and extracted approach trace for trial 14, under the original `physical_trial13` and `physical_trial14` folder names beside the runner. The runner creates a fresh output directory and requires the configured Gazebo and ROS 2 services.
