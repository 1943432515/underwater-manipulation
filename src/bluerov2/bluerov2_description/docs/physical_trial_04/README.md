# Physical trial 04

Trial 04 ran revision `bb54fd6` after starting Gazebo and MoveIt in ROS domain 168 and partition `candidate_clean_repro`. The target was reset to `[1.54, 0.05, -1.15]` m. The camera used `sphere_conic`. The contact and truth bridges ran as separate launch processes. Thirteen regression scripts passed before the run.

Pregrasp completed and a fresh visual lock was acquired. The initial base-frame estimate was `(0.554, 0.050, -0.068)` m. The new grasp goal was `(0.555, 0.053, -0.073)` m. The selected pregrasp image sequence shows the right finger clipping the sphere silhouette. The independent target trace shows little movement before right-tip contact. The observed shift is consistent with projection bias from partial occlusion.

The open-gripper contact guard cancelled the approach before closure. The maximum target displacement within the observed approach window was 0.426 mm. No physical transport or release occurred. Trial 05 preserves the initial visual geometry and uses the new pregrasp frame to confirm consistency and bound the prediction horizon. The target is assumed stationary over that short horizon and closure must still produce sustained bilateral contact.

`raw_records.zip` retains the passive contact, camera and target traces. `service_logs.zip` snapshots the shared restarted simulation logs, which can include subsequent activity. `analysis.json` uses recorder receipt ordering for phase windows. The runner retains its original local paths for provenance.
