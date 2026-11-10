# Integrated trial 38

Trial 38 ran from an independently built simulation install at `/home/qx012/bluerov2-clean.lBrvppQj/install`. The six required source packages built successfully with only ROS Jazzy sourced beforehand. The runtime prefix and environment record confirms all six packages came from that install, with no original workspace install in the recorded prefix variables. The code revision was `d89a672`.

Vehicle transit, arm reset, camera-driven approach, bilateral grasp, transport and release completed. The independent record contains 14,905 bilateral transport timestamps and zero fixed attachment events. The camera observer matched 733 estimates to truth, with median and maximum errors of 1.005 and 2.566 mm.

The overall result did not pass. The release truth window had 396 samples and a maximum gap of 153.876 ms, exceeding the 150 ms coverage threshold. Peak sampled release error was 0.715 mm and the interpolated error at two wall seconds was 0.602 mm. These errors do not override the failed coverage gate.

During this run the user requested a visible demonstration. Two GUI rendering attempts were made against the same world, including a rendering-backend change after the native window failed to display. This changed the observation workload during the run, and the trial cannot isolate its effect on timing. The manipulation mission took 417.46 wall seconds. The build and runtime evidence are retained alongside the original task logs.
