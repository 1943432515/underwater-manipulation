# Integrated trial 21

Trial 21 repeated the trimmed hull, 0.147 rad camera tilt, target `(1.54, 0.10, -1.15)` m, 3 mm grasp alignment gate, and 0.75 correction gain. It used `99758b9`, with a bounded half-step fallback when a fixed-roll alignment goal fails state validity before motion. Vehicle transit passed, the camera tilt feedback reached 0.14518 rad, and reset confirmed fresh target truth and vision.

The mission stopped immediately after receiving its inputs because the target collision object was absent from MoveIt's world scene. There was no pregrasp motion, closure, or placement. The fallback was not exercised. The camera and the asynchronous scene mirror can become ready at different times. The follow-up revision obtains scene ownership and synchronously inserts the current camera observation before tightening approach collision permissions and moving. The logical-attachment mode retains its original world-object check.
