# Integrated trial 32

Trial 32 used the same mission and reset script hashes, target position and control profile as trial 31. Gazebo camera Gaussian noise was enabled at a normalized configuration standard deviation of 0.03. Across the first 20 retained pre-approach frames per trial, the median spatial standard deviation of a fixed flat background patch was 0.000 for the baseline and 0.281 levels per 8-bit channel for trial 32. This checks that the actual image stream changed and describes the variation in that patch.

The vehicle transit and worksite hold passed. Among 847 camera estimates matched to truth, the median and maximum position errors were 1.043 and 2.655 mm. The stationary target recheck differed by 0.6 mm. The final approach was planned for 19.103 simulated seconds. Two alignment corrections reduced the predicted error to 2.2 mm before sustained bilateral contact. The contact-derived center shifted 5.8 mm during transport, and one placement correction reduced estimated error to 0.5 mm.

The independent observer recorded 14,970 unique bilateral transport timestamps and zero Gazebo fixed attachment events. The final scene audit passed. The 627 release truth samples had a maximum gap of 122.205 ms. Peak release error and the interpolated error at two wall seconds both rounded to 0.686 mm. The mission took 313.51 wall seconds and all integrated gates passed.

The comparison keeps the noise conditions separate and contains one result per condition. These data show successful execution in this particular camera perturbation trial. Additional repeats and larger observed pixel perturbations are needed to characterize noise sensitivity.
