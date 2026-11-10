# New collision-proxy model: frozen repeat batch 50–52

The [manifest](proxy_frozen_batch_50_52_manifest.json) was written **before** the three independent runs. It fixed Git revision `3db10a3192fd9f3d988c05b70d637aecf4cfff4d`, the target world `(1.54, 0.05, -1.15)` m, camera tilt 0.147 rad, grasp correction gain 0.75, jaw opening 0.42 rad, zero camera noise, zero water current, and hashes of the runner, mission, launch and key model files. Only ROS domain, Gazebo partition and output directory varied. The [machine-readable summary](proxy_frozen_batch_50_52_summary.json) checks the recorded configuration, effective ROS model hashes and task/trajectory results against that manifest.

| Trial | Integrated verdict | Release error at 2 s (mm) | Camera median / max error (mm) | Worksite max position error (mm) | Mission wall time (s) | MoveGroup attempts |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| [50](../integrated_trial_50/README.md) | pass | 1.383 | 1.026 / 2.692 | 0.469 | 226.23 | 5/5 successful |
| [51](../integrated_trial_51/README.md) | pass | 1.725 | 1.077 / 2.704 | 0.506 | 235.32 | 6/6 successful |
| [52](../integrated_trial_52/README.md) | pass | 2.277 | 1.042 / 2.628 | 0.172 | 235.00 | 6/6 successful |

All three independent restarts passed vehicle transit, worksite hold, camera and visual lock, bilateral physical-contact transport, final scene and release accuracy. Each recorded zero fixed Gazebo attachment events; bilateral contact samples numbered 13,947, 15,448 and 15,512. The largest two-second release error was 2.277 mm, within the fixed 6 mm threshold. Every run saved complete MoveGroup request/result pairs and three successful explicit grasp/alignment execution pairs. This is **3/3 observed passes for one frozen condition**, not an estimate of success probability across targets or disturbances. Trial 49 was an earlier validation run and is not included in this predeclared batch.

Each trial folder keeps directly readable summary and trajectory files, a SHA-256 manifest, and `raw_records.zip` with the full original output, including contact traces, camera images, logs and raw planning scenes. The original uncompressed output also remains in the Windows workspace `output/integrated_proxy_repeat_50` through `_52`.
