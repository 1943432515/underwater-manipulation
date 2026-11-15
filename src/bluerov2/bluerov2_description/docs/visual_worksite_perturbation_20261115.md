# Visual worksite disturbance trials (2026-11-15)

Frozen code revision: `205a46ef3dfb5224d6ffe1822265c6ae7a4d4595` (`main`). The sphere remained at world `(1.54, 0.12, -1.15)` m, and the placement marker remained at `(1.55, 0.20, -1.12)` m. Camera tilt was 0.147 rad, grasp correction gain 0.75, and jaw open angle 0.42 rad. Three conditions were run twice each in interleaved order: no disturbance, camera Gaussian noise standard deviation 0.12 in Gazebo's normalized image setting, and a constant world +Y current of 0.1 m/s. Each trial used a fresh ROS domain, Gazebo partition, and output directory. No failed run was replaced.

| Condition | Run | Complete task | Fixed marker error | Two-second release error | Camera mean position error | Max vehicle position error during mission |
| --- | ---: | --- | ---: | ---: | ---: | ---: |
| Baseline | 1 | Pass | 1.94 mm | 1.76 mm | 1.13 mm | 0.34 mm |
| Image noise 0.12 | 1 | Pass | 1.23 mm | 1.22 mm | 1.06 mm | 0.32 mm |
| +Y current 0.1 m/s | 1 | Pass | 2.97 mm | 1.97 mm | 1.05 mm | 6.61 mm |
| Baseline | 2 | Pass | 1.08 mm | 0.78 mm | 1.08 mm | 0.34 mm |
| Image noise 0.12 | 2 | Pass | 1.78 mm | 1.60 mm | 1.02 mm | 0.34 mm |
| +Y current 0.1 m/s | 2 | Pass | 3.95 mm | 2.55 mm | 1.07 mm | 5.46 mm |

**All six full trials passed.** The fixed marker error was below the 6 mm criterion in every run. The current publisher's connectivity check passed in both current runs. Vehicle hold error during manipulation was larger under current (5.46–6.61 mm maximum) than under the baseline (0.34 mm maximum). These figures are observed outcomes from two runs per condition, not estimates of failure probability or proof that noise has no effect. This batch recorded the configured camera noise but did not separately measure pixel-level noise in the image stream. Camera noise and current were tested separately, not together.

`manifest.json` contains each run's configuration and full assessment. `trials/` contains per-run analysis and visual worksite records, plus current delivery summaries where applicable. Complete Gazebo, contact, image-accuracy and trajectory logs remain under `/home/qx012/visual_worksite_perturbation_20261115` in WSL.
