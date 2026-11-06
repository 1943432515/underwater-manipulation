# Integrated trial 20

Trial 20 used the same trimmed hull, 0.147 rad camera tilt, target `(1.54, 0.10, -1.15)` m, and 3 mm grasp alignment gate as trial 19. It raised the existing grasp alignment correction gain from 0.50 to 0.75. The transit, camera tilt feedback, perception-dependent reset, and pregrasp visual lock all passed. The initial final approach plan fit the lock with 20.650 simulated seconds of motion and 44.827 seconds remaining at the check.

The first grasp correction reduced the predicted center error from 14.2 to 3.8 mm. The second correction's goal failed the fixed-roll collision state validity check before dispatch. The original diagnostic did not retain the contact pair, so the exact cause within the state validity response cannot be attributed to a particular body. The task stopped with jaws open, before any physical grasp or placement. During the observed manipulation attempt, the 920 vehicle samples showed at most 0.340 mm position error and 2.332 degrees attitude error. They do not cover transport or release.

The next controller revision reports the contact pair when the service returns one, and allows one smaller physical alignment step after this specific pre-execution rejection. The validity check, grasp gate and trajectory-time check still apply to the smaller candidate.
