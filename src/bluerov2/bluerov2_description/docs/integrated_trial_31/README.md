# Integrated trial 31

Trial 31 repeated the y = 0.05 m target at world `(1.54, 0.05, -1.15)` m using the mission and reset code from trial 30. Camera tilt, jaw opening and grasp correction gain remained 0.147 rad, 0.42 rad and 0.75. Gazebo camera noise was disabled. Both the transit and the full worksite hold passed.

The observer paired 847 camera estimates to truth, with median and maximum errors of 1.032 and 2.682 mm. The stationary target recheck at pregrasp differed by 0.2 mm. The final approach planned 19.266 simulated seconds, and two alignment corrections reduced predicted error from 13.6 to 2.7 mm. Bilateral contact was confirmed before lifting. The contact-derived center shifted 6.2 mm during transport. One placement correction reduced the estimated error from 6.6 to 0.8 mm.

The independent observer recorded 14,836 unique bilateral transport timestamps and no fixed Gazebo attachment events. The 620 in-window truth samples had a maximum gap of 105.908 ms. Peak release error was 0.734 mm, and error interpolated at two wall seconds was 0.515 mm. The final scene audit and all integrated gates passed. The manipulation mission took 315.13 wall seconds.

The matched batch contains one pass at each target position in trials 30 and 31. Further repeats are required to estimate success rates at each position. The saved baseline image check reports zero spatial variation in a fixed flat background patch across the first 20 retained images before approach. The archive-time fixture also supports the upcoming camera noise trial.
