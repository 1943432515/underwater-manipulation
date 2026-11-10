# Correction travel and grasp depth replay

These tests used the trial 14 robot and controller revision `6f3e478`. The complete recorded joint-space transport was replayed from a fresh physical grip. Correction was then replayed without reopening. The target truth and wrist and base transforms were paired at a common simulation timestamp. These are fixture outcomes before release.

## Reducing correction travel

The short profile scaled every correction joint displacement to 35% of the recorded travel and kept the original times. Repeats ran in full, short, short, full order. Scaling travel also scales joint velocities. The baseline wrist-relative pre-transport sphere depth was 190.15 mm.

| Correction | Wrist-relative slip (mm) | Base-frame goal error before (mm) | Base-frame goal error after (mm) |
| --- | ---: | ---: | ---: |
| Full | 8.78, 8.74 | 11.27, 11.33 | 8.28, 8.12 |
| 35% travel | 8.19, 8.08 | 11.31, 11.29 | 8.84, 8.82 |

Shortening this movement preserved most of the slip and did not improve final accuracy. The controller's correction policy was kept for the next end-to-end test.

## Seating closer to the modeled contact center

The next fixture changed only the initial wrist-axis spawn coordinate to 185 mm, retaining the original lateral coordinates and full transport and correction trajectories. Compare this condition with the two full-correction rows above. The frozen motion was originally planned for a different sphere seating and its goal error should not be treated as a closed-loop placement score.

| Initial axial coordinate | Transport slip (mm) | Correction slip (mm) | Goal error after replay (mm) |
| --- | ---: | ---: | ---: |
| 190.15 mm | 10.95, 10.92 | 8.78, 8.74 | 8.28, 8.12 |
| 185 mm | 0.187, 0.187 | 0.027, 0.026 | 6.50, 6.48 |

The placement residual increased from about 5.5 to 6.5 mm during the old correction with the new seating. The slip reduction therefore motivates a fresh camera-driven run with a tighter alignment tolerance and closed-loop replanning from the actual grip. It does not validate the original frozen correction for the new contact condition.

The JSON files retain the source waypoints, exact pose and error measurements, and independent contact audit. Extract each `trace.zip` next to its `summary.json` to rerun `analyze_timed_slip_replay.py <fixture directory>`. Replaying the fixtures additionally requires the original trial 14 `placement_motion.json` and approach trace under `physical_trial14`, beside the runners. The bounded-step generator starts from `run_transport_history_replay.py` in the preceding replay archive.
