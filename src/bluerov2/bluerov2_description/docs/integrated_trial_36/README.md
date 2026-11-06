# Integrated trial 36

Trial 36 repeated the y = 0.05 m target and controller profile from trial 35 with camera noise set to 0.12. In the fixed background patch across 20 pre-approach frames, the median spatial standard deviation was 5.326 levels per 8-bit channel. It was 0.000 at the baseline and 0.281 in trial 32 at the 0.03 setting.

Transit and worksite hold passed. The camera-guided task acquired visual lock, confirmed bilateral physical contact and completed transport and release. The independent contact observer recorded 13,934 unique bilateral transport stamps and no fixed attachment events. The peak release error and interpolated error at two wall seconds both rounded to 0.576 mm. The mission took 304.93 wall seconds.

The integrated result is a failure of evidence coverage. The primary camera observer exited before collecting paired samples when reading the run manifest raised FileNotFoundError. The original log and empty trace remain intact. A separate read-only observer collected 50 late visual-lock pairs, with 1.237 mm median and 2.667 mm maximum error. These samples are supplemental and do not establish pre-lock localization accuracy or change the integrated result.

The archive-time observer scripts tolerate temporary absence of the manifest until it is readable or their existing deadlines expire. The next run repeats the same noise and motion settings with the revised observer.

To reconstruct the raw image and telemetry directory, extract every `raw_records*.zip` into the same trial folder. The parts contain disjoint paths and preserve all original entries.
