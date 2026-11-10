# Physical trial 05

Trial 05 used revision `c15362f` in the restarted domain 168 simulation, the 80 mm pregrasp distance, and target `[1.54, 0.05, -1.15]` m. Thirteen regression scripts passed before the run. The handoff keeps the initial sphere estimate and obtains a separate fresh confirmation after pregrasp.

The pregrasp trajectory completed. The new camera estimate exceeded the 10 mm consistency threshold, so the task stopped before the final approach. The passive trace recorded zero target contact messages during pregrasp and a maximum target displacement of 0.077 mm. Frame `00259_241100000000.png` shows partial occlusion at the upper edge of the sphere. The enclosing radius declined from roughly 21.64 pixels in earlier clear images to 21.10 pixels in that frame. This supports an occlusion-related projection error and explains why the gate refused the estimate despite negligible true motion. The stored camera frames are sparse and the cited frame is near the decision time.

Trial 06 moves the confirmation position to a 130 mm pregrasp distance as an explicit experiment parameter. The 10 mm visual consistency threshold, unexpected-contact cancellation and bilateral closure gate remain in force.

`raw_records.zip` contains the passive contact and camera evidence. `service_logs.zip` snapshots the shared restarted simulation logs. `analysis.json` uses recorder receipt ordering for phase windows.
