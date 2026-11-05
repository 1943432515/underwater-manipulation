# Physical trial 07

Trial 07 ran revision `4673999` with 130 mm pregrasp and target reset `[1.54, 0.05, -1.15]` m. Gazebo domain, partition and detector configuration matched trial 06. The target remained nearly stationary during pregrasp, with maximum observed motion of 0.111 mm and zero approach contact messages. The pregrasp trajectory completed.

The camera confirmation expired before the final approach. The final recorded frame shows the sphere partially occluded by a finger. Reapplying the production HSV filter, morphology and contour calculation to that frame gives circularity 0.293, below the detector threshold of 0.35. The frame is a sparse observation near the stopped pose. The live detector logged missing target detections in the same period. Closure and the new contact center estimator were not exercised in this run.

Trial 08 changes the physical pregrasp view by −60 mm along planning-frame Y, selected to move the fingers away from the target’s camera ray. It retains the 130 mm stand-off, freshness and vision consistency limits, collision checks and bilateral contact requirements.
