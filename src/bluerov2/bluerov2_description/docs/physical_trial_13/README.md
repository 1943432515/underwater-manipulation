# Physical trial 13

Trial 13 tested revision `6f3e478` with immediate release, zero wrist roll, a 130 mm pregrasp distance, a −60 mm lateral offset, and a 3 mm pre-release tolerance. The initial world target was `(1.54, 0.05, -1.15)` m. The controller measured center errors of 5.7, 3.2, and 2.1 mm over two half-step corrections before releasing.

The workflow completed. The recorded transport included 12,862 unique bilateral contact timestamps and zero observed Gazebo attachment events. The post-release planning scene had no attached objects and contained the world target. The first and maximum observed error was 2.110 mm. Raw measurements at 1.942051 and 2.002139 wall seconds after release acknowledgement bracket the two-second endpoint. Interpolating the position gives a 1.892 mm error at two seconds. The legacy `two_second_error_m` field in `run.json` reports the final received sample rather than an interpolated endpoint. This trial passes the 6 mm accuracy check with bounded sampling gaps.

Source-time measurements estimate 0.512 mm world drift in the first simulated second following the last observed jaw contact. The 13 regression scripts passed for this revision. Raw camera and contact traces are in `raw_records.zip`. Shared service logs may include activity after this trial.
