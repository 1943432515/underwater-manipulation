# Visual worksite: simultaneous camera noise and current (2026-11-15)

Frozen source revision: `b6b9713cd71909433b5b9ff275f7164bdd77b2f5`. The sphere started at world `(1.54, 0.12, -1.15)` m, and the fixed placement marker was `(1.55, 0.20, -1.12)` m. Camera tilt was 0.147 rad, grasp correction gain 0.75, and jaw open angle 0.42 rad. This batch ran ten baseline trials and ten combined-disturbance trials, interleaved B1/C1 through B10/C10. Each trial used a fresh ROS domain, Gazebo partition, and output directory. No trial was replaced or omitted.

The combined condition used Gazebo camera Gaussian noise standard deviation 0.12 in its normalized image setting and a constant world `+Y` current of 0.1 m/s. Baseline used zero camera noise and zero current. The integrated pass check includes task completion, transit, visual worksite, manipulation, current delivery where requested, release accuracy, and a fixed-world-marker error at most 6 mm.

## Results

| Condition | Complete task | Fixed marker error, mm: mean (range) | Two-second release error, mm: mean (range) | Camera mean position error, mm: mean (range) | Max vehicle position error during mission, mm: mean (range) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Baseline | 10/10 | 1.85 (1.27–2.49) | 1.73 (1.18–2.51) | 1.10 (1.05–1.15) | 0.29 (0.24–0.35) |
| Combined | 10/10 | 3.14 (2.05–4.19) | 1.49 (0.94–2.09) | 1.15 (1.00–1.96) | 5.70 (5.33–6.31) |

All 20 full trials passed. The combined condition's fixed-marker error was higher in all ten interleaved pairs; its paired mean increase was 1.28 mm. Its largest observed fixed-marker error was 4.19 mm, below the 6 mm criterion. Vehicle hold error was larger under current, while the two-second release error did not show the same increase. These are different measurements: fixed-marker error is relative to the world marker, while release error follows the run's release target.

| Run | Condition | Result | Fixed marker, mm | Release at 2 s, mm | Camera mean, mm | Vehicle max, mm | Failure stage |
| ---: | --- | --- | ---: | ---: | ---: | ---: | --- |
| 1 | Baseline | Pass | 2.43 | 2.21 | 1.08 | 0.33 | — |
| 1 | Combined | Pass | 2.76 | 0.94 | 1.06 | 6.31 | — |
| 2 | Baseline | Pass | 2.03 | 1.94 | 1.10 | 0.24 | — |
| 2 | Combined | Pass | 2.61 | 1.10 | 1.07 | 6.31 | — |
| 3 | Baseline | Pass | 1.73 | 1.48 | 1.09 | 0.35 | — |
| 3 | Combined | Pass | 3.01 | 1.45 | 1.01 | 6.10 | — |
| 4 | Baseline | Pass | 1.27 | 1.40 | 1.05 | 0.32 | — |
| 4 | Combined | Pass | 4.00 | 1.72 | 1.24 | 5.52 | — |
| 5 | Baseline | Pass | 1.50 | 1.43 | 1.10 | 0.29 | — |
| 5 | Combined | Pass | 3.50 | 2.09 | 1.05 | 5.39 | — |
| 6 | Baseline | Pass | 2.26 | 1.98 | 1.10 | 0.27 | — |
| 6 | Combined | Pass | 3.57 | 1.86 | 1.00 | 5.33 | — |
| 7 | Baseline | Pass | 2.49 | 2.51 | 1.15 | 0.28 | — |
| 7 | Combined | Pass | 2.87 | 1.18 | 1.02 | 5.33 | — |
| 8 | Baseline | Pass | 1.46 | 1.31 | 1.10 | 0.27 | — |
| 8 | Combined | Pass | 4.19 | 1.98 | 1.05 | 5.62 | — |
| 9 | Baseline | Pass | 1.50 | 1.18 | 1.13 | 0.29 | — |
| 9 | Combined | Pass | 2.05 | 1.53 | 1.96 | 5.68 | — |
| 10 | Baseline | Pass | 1.86 | 1.90 | 1.12 | 0.28 | — |
| 10 | Combined | Pass | 2.79 | 1.01 | 1.04 | 5.43 | — |

## Evidence and scope

`visual_worksite_combined_20261115.json` stores the frozen job list, per-run configuration, full assessments, and failure-stage fields. `visual_worksite_combined_runner_20261115.py` is the exact batch orchestrator. Complete Gazebo, camera, contact, trajectory, and mission logs remain in WSL under `/home/qx012/visual_worksite_combined_20261115`. The current-delivery connectivity check passed in all ten combined trials.

These 20 simulations cover one sphere position, one noise setting, and one current direction and speed. They do not establish performance at arbitrary locations, under other disturbances, or on hardware. The batch records the requested camera noise setting but does not independently measure pixel-level noise. Success counts in ten runs do not establish a failure probability.
