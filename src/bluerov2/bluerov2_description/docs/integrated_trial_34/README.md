# Integrated trial 34

Trial 34 started a fresh no-noise trial at world `(1.54, 0.05, -1.15)` m. The first read of MoveIt's planning scene timed out before the verifier sent a vehicle offset command. There were no completed transit legs and the manipulation runner did not start. The original exception text mentions the pose-hold parameter service because both clients shared a generic timeout handler. The traceback identifies the actual pending call as `GetPlanningScene`.

This attempt is included as a transit-stage failure. The launch manifest records the intended target and configuration, while mission and reset runtime hashes are absent because that subprocess never ran. The batch tool therefore does not assign it to a verified runtime profile. The original logs are bundled in `service_logs.zip`.

The archive-time verifier adds bounded retries to that read-only check. Offset commands retain the single-request behavior. The older verifier used for this trial is retained in the trial 33 archive.
