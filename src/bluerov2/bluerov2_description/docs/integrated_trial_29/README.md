# Integrated trial 29

Trial 29 used the same mission controller and settings as trial 28, moving the target from y = 0.05 m to y = 0.10 m. The vehicle passed the outbound and return transit gates. Camera tilt feedback reached 0.145500 rad for a 0.147 rad command.

The manipulation workflow stopped on the initial read of the MoveIt planning scene during reset. The read returned no response before its deadline. It stopped before moving the arm or jaws or respawning the target, so this trial supplies no grasp, transport, or release measurements. The MoveIt shutdown log includes a segfault after the stop signal. Its timing does not establish why the scene read timed out.

The matched baseline summary counts one integrated pass in two attempts under the original configuration. It counts the reset interruption as an unsuccessful integrated attempt. Commit `9ce3eec` subsequently added bounded retry to that read, with a regression test for the single-call default used by mutations. The bundled evaluation scripts are the archive-time tools. The runtime mission script hash and parameters are recorded in the trial run manifest.
