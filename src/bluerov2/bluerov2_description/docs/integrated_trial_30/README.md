# Integrated trial 30

Trial 30 repeated trial 29 at world `(1.54, 0.10, -1.15)` m with the same mission code, control profile, 0.147 rad camera tilt, 0.42 rad jaw opening and 0.75 grasp correction gain. The reset code at `9ce3eec` allows bounded retries of the initial scene read. Reset completed with fresh target truth and vision, and no retry was logged in this run.

The vehicle passed outbound and return transit and maintained position through approach, transport and release. The vehicle observer retained 1,080 samples with a maximum position error of 0.442 mm and attitude error of 2.334 degrees. The camera observer paired 931 detections to truth, with 0.769 mm median and 2.744 mm maximum error.

The pregrasp motion completed and the visual lock confirmed a 2.8 mm difference. Final approach used 20.661 simulated seconds. Two alignment corrections reduced predicted error from 14.3 to 2.4 mm, followed by sustained bilateral contact. The contact-derived center shifted 4.2 mm during transport. One placement correction reduced the estimated error from 3.6 to 1.4 mm before release. The mission took 321.58 wall seconds.

The independent evaluator recorded 12,428 unique bilateral transport timestamps and zero fixed Gazebo attachment events. The final planning scene contained the world target and no attached objects. The 634 release-window samples had a 112.420 ms maximum gap. Peak position error was 1.377 mm, and the interpolated error at two wall seconds was 0.916 mm. All integrated gates passed.

The batch summary separates trials 28 and 29 from trial 30 because the reset code changed. Trial 30 establishes a pass at this position under the current reset profile. It does not establish a repeatability rate.
