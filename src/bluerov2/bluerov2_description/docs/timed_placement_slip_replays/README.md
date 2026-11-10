# Source-timed replay of trial 14 placement slip

These Gazebo diagnostics used the trial 14 model and controller revision `6f3e478`. We selected joint state samples from the measured trajectory between the first correction's planning and completion log events. The 111 unique waypoints cover 2.718 simulated seconds with a maximum source gap of 35 ms. The trajectory is a replay of sampled feedback, so the original MoveIt command, interpolation and simulator state are not identical.

| Condition | Repetitions | Wrist-relative slip across correction and settling (mm) |
| --- | ---: | ---: |
| Reclose at correction pose, endpoint command | 2 | 0.919, 0.921 |
| Reclose at correction pose, source-timed command | 2 | 0.999, 0.987 |
| Reclose before transport, then replay transport and correction continuously | 2 | 8.853, 8.647 |

The first fixture used the same post-transport spawn offset, start joints, end joints and duration for both profiles in endpoint, timed, timed, endpoint order. The timed profile tracked the source path more closely, with roughly 0.0046 rad RMS Euclidean joint error against 0.0094 rad for the endpoint profile. That comparison includes controller and communication latency. Both produced around 1 mm of slip.

The second fixture spawned and reclosed at the original pre-transport wrist-relative center and replayed the measured transport path. The wrist-relative center moved 10.897 and 10.901 mm during transport, compared with 11.007 mm in the original run. Before correction it was within 0.223 and 0.205 mm of the original correction start. The correction used the same 111 waypoints and tracking RMS as in the correction-only timed runs. With the grip maintained through transport, the large slip returned on both repeats. All six fixtures had bilateral contacts across correction, with zero observed fixed attachment events.

The center alone was insufficient to characterize how the sphere would move under the next command. This result isolates the effect of reaching the correction pose through the recorded transport sequence versus reclosing there. It leaves the effects of surface contact, preload and motion history within that sequence unresolved. The fixtures spawn with truth and replay joint feedback, so they do not score perception, planning, or the final placement error.

To reproduce the analysis, extract each `trace.zip` alongside its `summary.json` and run `python3 analyze_timed_slip_replay.py <fixture directory>`. Running the fixture additionally requires the original trial 14 approach trace and `placement_motion.json` under `physical_trial14` next to the runner, plus the live ROS 2 and Gazebo services. The archived generator also takes the runner from the prior `placement_slip_fixture` archive as its template.
