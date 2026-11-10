# Integrated trial 55: controlled variation

Only the requested world-frame y water current changed to 0.1 m/s. This is one run in the predeclared [one-factor comparison](../evaluation/proxy_variations_53_55_README.md), using the same effective BlueROV2 and Reach model hashes as the fixed-condition baseline. The integrated physical pick-and-place verdict was **pass**. Its measured values are in `analysis.json`, `manipulation/release_accuracy.json` and the comparison summary. One run does not establish a condition-specific success rate.

`manipulation/motion_trajectories.jsonl` preserves the full MoveIt requests, scenes, planned trajectories and execution results. `manipulation/motion_evidence_manifest.json` records effective package and model hashes plus the paired-event audit. `raw_records.zip` contains every original output file; `hashes.json` records each file's SHA-256 and the archive SHA-256. `current_delivery_summary.json` records the ROS-side current-delivery check.
