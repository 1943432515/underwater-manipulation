# Trial 14: third lateral target position

Revision a5e2eb5; task implementation unchanged from trial 13. Candidate sphere_conic detector runtime parameter verified before starting. Same running world; target reset to [1.54, 0, -1.15] m. Explicit wrist roll pi/2, default jaw opening .35 rad.

Full reset, pregrasp (637 points), grasp (116), placement (133), open and release completed, task exit 0. Fresh grasp alignment about 3 mm; executed estimated placement error 1.1 mm. Independent attached-then-detached observer: release error 1.331 mm, about 2 s later 1.697 mm. Truth Pose topics are reception paired, not source synchronized. Final scene audit: no attached objects, target present in world.

Trace begins before reset. analyze_approach.py reproduces displacement and jaw ranges in task windows from raw trace. Sparse raw images archived separately. Three candidate+wide-opening locations now have completed workflows (11, 13, 14), but initialization failure 12 remains included in the history. They do not establish a long-term success rate, clean-start reproducibility, contact forces or frictional grasp. Trial 11 predates the capture-time TF fix. Further frozen repeated evaluation is required.
