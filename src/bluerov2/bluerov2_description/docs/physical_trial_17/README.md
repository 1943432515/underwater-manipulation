# Physical trial 17

Trial 17 reran the trial 16 target position `(1.54, 0.10, -1.15)` m with the same physical contact, camera, grasp and release profile. The live Gazebo model still used the original hull inertial origin. The controller revision `9284d2c` first plans the physical final approach and alignment moves, checks the simulated duration against the current visual lock time, then sends the selected trajectory through MoveIt execution. It keeps a 5 s dispatch and alignment reserve for the first approach and a 1 s reserve for each alignment correction. The 45 s visual lock expiry check remains in effect.

The first final approach plan was 20.098 simulated seconds, with 44.880 seconds left when checked. The first correction was 1.543 seconds, with 24.750 seconds left. The controller accepted both first plans, so this run validates successful dispatch through the new planning and execution path. The separate dispatch regression presents a 48 s plan followed by an 18 s plan and checks that only the second is executed. All 13 regression scripts passed for the controller revision.

The visual lock confirmation differed by 0.6 mm from the original estimate. Predicted alignment decreased from 9.4 mm to 2.4 mm after one correction, and both fingers confirmed contact. The first tactile estimate of the sphere center was `(-1.76, -0.16, 187.33)` mm in the wrist frame.

The controller completed the task. One tactile correction reduced the estimated placement error from 4.7 to 2.7 mm before jaw opening. Independent truth measured a 2.617 mm maximum error and a 2.181 mm interpolated error at two wall seconds after acknowledgement. The 6 mm acceptance check passed. The trace recorded 9,004 unique bilateral transport contact timestamps, zero observed fixed attachments and a final planning scene with the target in the world and no attached object.

The supplemental source-time observer recorded transformable truth. The last observed jaw contact was 40 ms after opening started. The object moved 0.837 mm in world coordinates over the next simulated second. The post-release wall-time acceptance and this simulated-time contact diagnostic are separate measurements.

Before visual lock, the 687 camera samples had 0.739 mm median and 2.574 mm maximum error. After lock, the 217 raw estimates had 3.328 mm median and 6.424 mm maximum error. Trial 16 used the previous controller revision, so these two runs show a recovery at the same position without establishing a success rate for the revised controller.
