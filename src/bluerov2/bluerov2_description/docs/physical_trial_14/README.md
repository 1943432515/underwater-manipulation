# Physical trial 14

Trial 14 repeated trial 13's `6f3e478` profile, reset position, and 3 mm pre-release gate. It acquired the visual lock, confirmed sustained contact on both fingers, and transported the sphere. The passive trace recorded 16,472 unique bilateral contact timestamps during transport and zero observed Gazebo attachment events.

The controller measured errors of 11.2, 6.4, 7.3, and 7.6 mm before and after the three corrections. It stopped at the release gate while retaining grip, so no post-release accuracy data are available. The terminal status is a failed placement. The empty `release_source_truth.jsonl` is consistent with the absence of a release event.

The estimated wrist-relative center shifted 11.01 mm during the initial place motion, then 6.73, 7.37, and 4.30 mm during the three corrections. Trial 13 measured 5.37, 0.07, and 0.11 mm over the initial place motion and its two corrections. The recorded axis B excursion during all trial 14 corrections was below 0.005 rad. The two trials began transport with different lateral sphere offsets in the wrist, −1.10 mm in trial 14 and −4.55 mm in trial 13. These observations document slip despite small roll excursion. They do not isolate the effect of the initial grip geometry, pitch motion, or correction size.

`placement_motion.json` aligns the task log and passive trace by wall time. `raw_records.zip` contains the underlying camera and contact traces. Shared service logs may include activity after this trial.
