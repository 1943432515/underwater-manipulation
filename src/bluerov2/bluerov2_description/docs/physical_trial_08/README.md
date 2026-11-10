# Physical trial 08

Trial 08 ran revision `b2bc958`, with 130 mm stand-off and a −60 mm Y offset for the pregrasp view. The offset was selected after the recorded partial occlusion in trial 07. The target was reset to `[1.54, 0.05, -1.15]` m in the same domain 168 world.

The pregrasp confirmation differed from the initial visual estimate by 0.3 mm and passed the 10 mm gate. The task aligned, closed on the sphere and confirmed sustained bilateral contacts. Its source-stamped contact estimate was `(0.000325, -0.000114, 0.187680)` m in the wrist before transport, with 0.21 mm normal disagreement. The place trajectory completed. After transport, the wrist-relative estimate was `(-0.002815, -0.000134, 0.181302)` m. This 7.1 mm change identifies motion of the physical load relative to the wrist estimate during the trial. The task measured 7.26 mm final center error and kept the jaws closed, so this trial has no release accuracy result.

Revision `acfcd89` permits one correction for a finite error no greater than 20 mm, checks the updated MoveIt payload pose, and remeasures with the 6 mm release tolerance. The separate recovery attempt from this trial's retained state stopped before moving after it lost sustained bilateral contact. The next trial starts from a clean reset and invokes the correction within the same mission.
