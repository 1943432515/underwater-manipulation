# Integrated trial 50: frozen collision-proxy repeat

This is run 1/3 in the predeclared [new-model frozen batch](../evaluation/proxy_frozen_batch_50_52_README.md). The fixed source, parameters and planned run identifiers are in the batch manifest. This run passed the independent vehicle transit, hold, camera, bilateral physical-contact transport, final scene and release gates. Its exact measurements are in `analysis.json`, `manipulation/release_accuracy.json` and the batch summary.

`manipulation/motion_trajectories.jsonl` contains the full MoveIt planning requests, scenes, results and explicit grasp execution actions. `manipulation/motion_evidence_manifest.json` records the Git revision, effective ROS package/model hashes and paired-event audit. `raw_records.zip` retains all original output files; `hashes.json` records per-file and archive SHA-256 values. This trial contributes one observation to the three-run fixed-condition batch, not a general success-rate estimate.
