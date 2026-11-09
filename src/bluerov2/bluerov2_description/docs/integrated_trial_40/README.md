# Integrated trial 40

Trial 40 ran headlessly from the independent install with the same baseline target, camera tilt, jaw opening and grasp gain as trial 38. The revised transit verifier collected rejection diagnostics in both legs. Each leg reached two simulated seconds of valid hold. There were no recorded stale-feedback rejections or attitude-limit violations; initial missing feedback, command-transition samples and position convergence are reported separately in the original transit record.

The task completed bilateral grasp, transport and release. It recorded 13,786 unique bilateral transport stamps and no fixed attachment events. Peak release error was 1.781 mm and error at two wall seconds was 1.415 mm. The 690 release samples had at most 84.861 ms between samples, so the release accuracy gate passed.

The integrated result remains a failure. The camera, contact and vehicle observers missed the initial approach phase, and the retained camera accuracy samples start only after visual lock. Logs show that the publisher sent the initial phase. Its volatile durability did not retain that notification for subscribers discovered later.

The archive-time publisher and phase subscribers use transient-local durability to retain recent phases. A separate ROS test published the initial phase before creating five observer subscriptions, verified delivery to all five, and confirmed that an existing volatile subscriber still received subsequent messages. The task's 13 existing regression scripts also passed. This repair was applied after trial 40 ended and has not changed this trial's result.
