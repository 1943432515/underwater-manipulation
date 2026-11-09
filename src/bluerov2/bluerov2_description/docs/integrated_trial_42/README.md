# Integrated trial 42

Trial 42 used the same headless clean ROS 2 install, mission and observer scripts, camera tilt (0.147 rad), jaw opening (0.42 rad) and grasp correction gain (0.75) as trial 41. Only the target y coordinate changed from 0.05 to 0.10 m, giving world target `(1.54, 0.10, -1.15)` m. The archived configuration and mission hash identify the exact version; the GUI remained closed.

Both transit legs completed the required two simulated seconds of valid hold. The camera and contact observers retained the initial `approach_started` phase. The independent camera observer paired 693 samples before visual lock and 235 after, with 0.821 mm median error and 3.214 mm maximum error. The vehicle observer covered all required operation phases; maximum worksite position error was 0.749 mm, maximum attitude error was 2.331 degrees, and maximum simulated-time sample gap was 114 ms.

The physical task completed visual lock, pregrasp, grasp correction, bilateral contact transport and release. The contact observer counted 11,609 bilateral transport stamps and no fixed Gazebo attachment events. The final planning scene check passed. The release observer measured 0.350 mm error at two wall seconds and 0.471 mm maximum error in the two-second window. Its 791 samples had at most 83.294 ms between samples, below the 150 ms coverage limit. All integrated gates passed.

`analysis.json`, the run manifest, contact and camera traces, full logs and `hashes.json` retain the independent evidence. Trial 41 is the matched y = 0.05 m comparison in the same installed environment and code version. The two successes document this controlled change; they do not estimate a broad success probability.
