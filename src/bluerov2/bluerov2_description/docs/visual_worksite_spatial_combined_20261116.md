# Visual worksite spatial test with combined disturbances (2026-11-15–16)

Frozen repository revision: `a47992dbc75f407dd33d3fd7e482b01e09bd8828`. The sphere was tested at four corners of the previously used visible position grid, all at `z=-1.15` m. Each corner was run twice in interleaved order: all four first repeats, then all four second repeats. Each trial had a fresh ROS domain (210–217), Gazebo partition, and output directory. No failed trial was replaced.

Every run used camera Gaussian noise standard deviation `0.12` in Gazebo's normalized image setting and a world `+Y` current of `0.1 m/s`. Camera tilt was `0.147 rad`, grasp correction gain `0.75`, and jaw open angle `0.42 rad`. The placement marker stayed at world `(1.55, 0.20, -1.12)` m. The vehicle worksite gate required error at most `3 mm` continuously for two simulated seconds; the fixed marker tolerance was `6 mm`. The release trace also required no sample gap above `0.15 s`.

## Results

| Sphere world position (x, y) m | Run | Full assessment | Worksite settle error | Fixed marker error | Camera mean error | Reason if not passed |
| --- | ---: | --- | ---: | ---: | ---: | --- |
| (1.50, 0.08) | 1 | Fail | — | — | — | Vehicle did not hold within 3 mm; manipulation never started |
| (1.54, 0.08) | 1 | Pass | 1.47 mm | 4.35 mm | 1.03 mm | — |
| (1.50, 0.16) | 1 | Pass | 2.59 mm | 4.06 mm | 1.05 mm | — |
| (1.54, 0.16) | 1 | Pass | 1.28 mm | 3.45 mm | 7.25 mm | — |
| (1.50, 0.08) | 2 | Fail | — | — | — | Vehicle did not hold within 3 mm; manipulation never started |
| (1.54, 0.08) | 2 | Pass | 1.85 mm | 5.90 mm | 1.04 mm | — |
| (1.50, 0.16) | 2 | Fail | 2.59 mm | 3.48 mm | 1.06 mm | Release trace gap `0.161 s` exceeded the `0.15 s` evidence limit |
| (1.54, 0.16) | 2 | Pass | 1.23 mm | 2.92 mm | 7.04 mm | — |

**Five of eight full assessments passed.** Six trials reached manipulation and placed the sphere within the 6 mm fixed marker tolerance. The other two trials never started manipulation because the worksite gate did not pass. The second `(1.50,0.16)` trial physically placed the sphere within tolerance and had a `0.49 mm` interpolated release error at two seconds, but its release evidence failed the sampling coverage requirement. It remains a failed full assessment.

At `(1.50,0.08)`, the vehicle truth trace approached the commanded worksite but stayed outside the 3 mm gate. The smallest recorded errors were `4.51 mm` and `4.45 mm`; the final errors were also `4.51 mm` and `4.45 mm`. The final offset was almost entirely in world `+Y`: `4.50 mm` and `4.44 mm`. This repeatable residual is consistent with difficulty rejecting the `+Y` disturbance at this worksite. The prior undisturbed grid used an older revision and only one trial here, so this batch alone does not establish the current as the sole cause.

At `(1.54,0.16)`, both full tasks passed, but the camera position-error means were `7.25 mm` and `7.04 mm`, with maxima `15.99 mm` and `20.01 mm`. The camera metric is recorded separately from the task pass criterion; these runs should not be cited as evidence of sub-3-mm vision accuracy. At `(1.54,0.08)`, the second fixed marker error was `5.90 mm`, close to the 6 mm tolerance.

## Evidence and next engineering work

`visual_worksite_spatial_combined_20261116.json` contains the frozen job list and all eight assessments, including failed runs. `visual_worksite_spatial_diagnostics_20261116.json` preserves the calculated worksite residuals and release coverage failure. `visual_worksite_spatial_combined_runner_20261116.py` is the exact batch orchestrator. Full camera, vehicle, current, Gazebo, contact, and trajectory logs remain under `/home/qx012/visual_worksite_spatial_combined_20261115` in WSL.

The next control task is to diagnose and reduce the steady `+Y` worksite error at `(1.50,0.08)` without relaxing the existing gate. The next measurement task is to prevent or explicitly handle release-trace gaps above `0.15 s` and to investigate the camera-error increase at `(1.54,0.16)`. Changes should be evaluated in a separate batch; these eight frozen results must remain unchanged.

This test covers four visible, collision-free positions, one depth, and one disturbance combination in simulation. Two runs per position are too few to estimate a reliable success probability or claim general performance at arbitrary positions.
