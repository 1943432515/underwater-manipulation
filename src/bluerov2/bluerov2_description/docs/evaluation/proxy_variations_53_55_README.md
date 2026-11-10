# New collision-proxy model: one-factor variation trials 53–55

The [plan](proxy_variations_53_55_plan.json) was written **before** these runs, fixing Git revision `e9d8ea5d6f2f1041be80f6b57108a1e5e1a854ad`, source hashes and the baseline settings from trials 50–52. Each run changed one factor only: target lateral position, camera noise, or world-frame y current. The [machine-readable audit](proxy_variations_53_55_summary.json) checks the recorded settings, version, effective ROS model hashes, physical task and complete trajectory evidence against this plan.

| Trial | Changed factor | Integrated verdict | Release error at 2 s (mm) | Camera median / max error (mm) | Worksite max position error (mm) | Mission wall time (s) |
| --- | --- | --- | ---: | ---: | ---: | ---: |
| [53](../integrated_trial_53/README.md) | target y: 0.05 → 0.10 m | pass | 0.625 | 0.806 / 2.844 | 0.187 | 241.99 |
| [54](../integrated_trial_54/README.md) | image noise stddev: 0 → 0.12 normalized units | pass | 3.050 | 0.960 / 2.826 | 0.492 | 238.98 |
| [55](../integrated_trial_55/README.md) | world y current: 0 → 0.1 m/s | pass | 1.485 | 0.964 / 2.549 | 8.631 | 233.22 |

All three runs passed vehicle transit, worksite hold, visual lock, bilateral physical-contact transport, final scene and release checks. MoveGroup attempts numbered 5, 6 and 6, with no failed attempts in these runs. They recorded no fixed Gazebo attachment events. The observation of **3/3 passes across three different settings** is not a repeatability or success-rate estimate for any changed condition: each condition has one run, and planning/execution can vary between runs.

For [camera image evidence](proxy_camera_noise_50_54.json), a fixed flat background patch in 20 saved pre-approach frames had median spatial variation 0.000 in baseline trial 50 and 4.695 8-bit gray levels in noise trial 54. This confirms visible image perturbation, not a calibration of Gazebo's noise shader. The noise run still passed once; its apparent numerical differences from baseline cannot be assigned to noise alone.

In trial 55, `current_delivery_summary.json` reports 618 publisher samples, at least one ROS subscriber throughout, a 0.511 s maximum sample gap and `current_delivery_ok=true`. This checks the ROS-side delivery path and publisher liveness. It does not independently measure the hydrodynamic force applied by Gazebo. The larger worksite position error (8.631 mm) is an observed response in this run, not an isolated causal estimate.

Each trial folder contains direct summary and trajectory files plus a SHA-256 manifest. Trials 53 and 55 have `raw_records.zip`; trial 54 has five `raw_records_part_*.zip` files because its noisy PNG frames made one archive exceed GitHub's 100 MB limit. The ZIP members together retain the full original output: contact traces, images, logs, current records where applicable and full MoveIt scenes. Uncompressed outputs remain in the Windows workspace `output/integrated_proxy_variation_53` through `_55`.
