# Integrated trial 27

Trial 27 used the same controller hash and physical settings as trial 26 at `(1.54, 0.05, -1.15)` m. Two previously identified retired Gazebo processes had been stopped. Only the new Gazebo instance was active during the observed reset. Transit, camera tilt, reset and synchronous scene initialization passed.

The first pregrasp IK query returned `NO_IK_SOLUTION` (`-31`) with collision-aware IK enabled. The task stopped before sending a pregrasp motion. The service result does not distinguish no kinematic solution from rejection by the collision callback. This run contributes a failed attempt and no release-window evidence. It cannot test whether clearing retired processes improves release sampling.

The next controller attempts the original pregrasp followed by candidates 15 and 30 mm farther from the target along the same approach axis, preserving the lateral camera offset. Only a no-IK-solution or fixed-wrist state rejection before execution can advance to the next candidate. The normal visual recheck, collision checks, closure gate and timing gate remain in effect. Trial 28 repeats the same world target.
