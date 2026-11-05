# Physical trial 12

Trial 12 ran revision `9a46ca9` from the same target reset and with the same zero roll, pregrasp and lateral-offset parameters as trial 11. The release command was the only profile change, using a 0.8 s simulated-time ramp. Randomized MoveIt planning produced a different approach path and the held sphere moved differently relative to the wrist. This pair of full runs cannot by itself isolate the ramp's effect.

The task completed the physical workflow. The transport changed the estimated wrist-relative sphere center by 12.6 mm. After one corrective movement the measured center error was 5.2 mm, within the 6 mm gate. Once release started, the last observed jaw contact was 0.556 s into the simulated ramp. The release acknowledgement arrived 0.249 simulated seconds later. These receipt timestamps bracket the sequence and do not identify the exact instant of physical separation.

The observer using source-time target truth and TF found an error of 14.6 mm at the last observed contact and 31.8 mm one simulated second later. The target moved 38.9 mm in world coordinates over that interval. The release acknowledgement observer measured 11.4 mm at its first sample and 37.4 mm near two wall seconds. The ramp workflow therefore missed the placement target. The immediate-release option remains the default, and a stationary wrist fixture tests release rates separately from transport.

The 13 regression scripts passed, including the new simulated-time ordering check for the ramp. `release_source_truth.jsonl` and `release_contact_analysis.json` retain source-time measurements. `raw_records.zip` holds the full camera and contact traces. The service logs are shared world snapshots and can include subsequent activity.
