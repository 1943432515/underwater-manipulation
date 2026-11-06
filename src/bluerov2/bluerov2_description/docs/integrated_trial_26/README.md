# Integrated trial 26

Trial 26 repeats the trial 25 target `(1.54, 0.05, -1.15)` m using controller `0ca1b53`. Hull trim, camera tilt, 0.42 rad jaw opening, 0.75 grasp correction gain and the 3 mm closure gate match. The controller caps the physical alignment joint goal tolerance at 0.003 rad. The first grasp, pregrasp, placement, and logical mode retain their normal goal tolerances.

An offline kinematic audit used the last recorded trial 25 arm joints and the expanded model. Sampling 81 combinations in the independent joint goal box gave a maximum contact-center displacement of 5.355 mm at a 0.010 rad tolerance and 1.605 mm at 0.003 rad. These are displacement samples around measured joints, rather than measured controller errors.

Trial 26 passed transit, reset and visual lock. The final approach plan took 19.441 simulated seconds. The two tighter alignment steps reduced predicted error from 11.3 to 4.3 to 1.2 mm, below the existing closure gate. Both fingers established sustained contact, with a wrist-relative sphere center of `(0.23, -0.17, 185.51)` mm at pickup.

The manipulation workflow completed in 347.05 wall seconds. The target moved 1.62 mm relative to the wrist during transport. The controller measured 1.7 mm before opening. The independent contact trace contains 13,970 distinct bilateral stamps during transport and zero observed fixed attachment events. The final planning scene had the target in the world and no attached objects. The supplemental source-time observer found 0.421 mm of world drift in the first simulated second after the last observed jaw contact.

The primary wall-time truth observer measured at most 1.722 mm error in recorded samples and 1.592 mm at the interpolated two-second endpoint. The largest raw sample gap was 171.872 ms, between 1.419290 and 1.591162 wall seconds after release acknowledgement. The verifier allows at most 150 ms. This run therefore has incomplete release coverage and does not pass the integrated acceptance gate. The supplemental source-time record does not fill that wall-time coverage gap. The worksite hold criterion passed, with 1,013 vehicle samples, 0.354 mm maximum position error and 2.265 degree maximum attitude error.

After the trial, two Gazebo processes from retired isolated worlds were found still using CPU. Both were stopped after confirming their identity and the absence of active tasks in their domains. Trial 27 repeats the same position and thresholds. Resource contention is a possible cause of the gap, but the trial alone does not identify the cause.
