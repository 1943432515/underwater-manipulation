# Integrated trial 37

Trial 37 repeated the 0.12 camera noise setting and y = 0.05 m target from trial 36. Mission, reset and transit verifier hashes matched. The passive camera recorder and its manifest reader have explicit hashes in the run manifest.

Transit, worksite hold, visual lock, physical transport, release and the final scene audit passed. The camera recorder exited successfully and matched 845 estimates to source-stamped truth. It collected 625 before visual lock and 220 during final approach. Median position error was 0.922 mm and maximum error was 3.572 mm. The pregrasp visual recheck differed by 0.5 mm. Two alignment corrections brought predicted grasp error from 11.3 to 0.9 mm before sustained bilateral contact.

The independent observer recorded 14,624 unique bilateral transport timestamps and no fixed Gazebo attachment events. The 624 release samples had a maximum gap of 120.961 ms. Peak release error was 1.771 mm, and error at two wall seconds was 1.587 mm. The mission took 322.23 wall seconds. All integrated gates passed.

Trial 36 remains a separate attempt with incomplete camera evidence. These two trials completed the physical workflow under the 0.12 setting, and trial 37 provided the full required evidence. Extract all `raw_records*.zip` into one directory to recover the original images and traces.
