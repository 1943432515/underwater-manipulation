# Fixed-target headless repeatability trial — 2026-11-13

## Protocol

- Frozen source revision: `2e338a2649adb2fc1110097fcfbcec1103e2288b`.
- Ten sequential, independent Gazebo runs; GUI disabled. No failed run was replaced or retried.
- Target world position: `(1.54, 0.05, -1.15)` m.
- Camera tilt: `0.147` rad; camera noise: `0`; water current: `(0, 0, 0)` m/s.
- Grasp correction gain: `0.75`; jaw opening angle: `0.42` rad.
- ROS domains: `201`–`210`; each run used a distinct Gazebo partition.
- The integrated evaluator requires transit, worksite hold, visual lock and release checks to pass. Its release position tolerance is `6 mm`; its maximum allowed release-truth sampling gap is `150 ms`.
- The ten saved `configuration.json` files were checked and have one distinct set of source revision and task parameters.

## Results

| Run | Integrated result | Release error at 2 s (mm) | Failed stage / note |
| --- | --- | ---: | --- |
| 01 | Pass | 1.205 | — |
| 02 | Pass | 1.817 | — |
| 03 | Pass | 1.624 | — |
| 04 | Pass | 1.712 | MoveIt retried one grasp plan and recovered |
| 05 | Pass | 2.660 | — |
| 06 | Pass | 2.089 | — |
| 07 | Pass | 2.107 | — |
| 08 | Pass | 1.096 | — |
| 09 | **Fail** | 1.505* | Release-truth sampling coverage |
| 10 | Pass | 0.759 | — |

**Integrated success:** 9/10 = 90% in this fixed-target, zero-current, zero-noise batch. Among the nine accepted runs, mean two-second release error was **1.674 mm**, with minimum **0.759 mm** and maximum **2.660 mm**. All ten robot workflows reached `workflow_completed`; the one integrated failure was in independent measurement coverage.

\* Run 09's interpolated two-second position error was 1.505 mm, below 6 mm. The largest sampling gap in the release window was **152.275 ms**, exceeding the evaluator's 150 ms coverage limit. Therefore `coverage_ok=false` and `release_accuracy_pass=false`; its error estimate must not be counted as an accepted placement. The measured release-window maximum position error was 1.791 mm.

These ten runs establish an observed result for one target position and one fixed environment. They do not estimate performance under other target positions, image noise, or water current.

## Evidence

- `manifest.json`: frozen inputs and planned sample count.
- `summary.json`: machine-readable per-run outcomes and statistics.
- `run_01` through `run_10`: independent `configuration.json`, `analysis.json`, raw trajectories, truth samples and service logs.
- `run_01.log` through `run_10.log`: runner stdout and diagnostics.
- `progress.log`: actual start and end times and process exit codes.

The complete raw records are stored locally under the desktop thesis workspace at `output/repeatability_fixed_20261113/`; they are not included in GitHub. After the batch, no Gazebo, ROS launch, MoveIt or task-runner processes remained.
