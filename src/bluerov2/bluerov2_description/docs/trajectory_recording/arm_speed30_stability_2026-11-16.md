# 30% Arm Speed: Ten Repeated Simulation Trials

## Setup

- Code revision tested: `7edfd155704223e4da13923fb6248019e4b6ab3f`.
- Ten sequential, headless trials with separate ROS domains and Gazebo partitions.
- Arm velocity and acceleration scaling: `0.30` each.
- Ball world position: `(1.54, 0.12, -1.15)` m.
- Constant world-frame current: `(0, 0.10, 0)` m/s.
- Camera tilt: `0.147` rad; camera noise standard deviation: `0.12` normalized pixels.
- Grasp correction gain: `0.75`; jaw opening: `0.42` rad.
- Fixed placement marker: `(1.55, 0.20, -1.12)` m. Acceptance threshold: 6 mm marker-center error.
- Raw evidence: `/home/qx012/arm_speed30_repeat_20261116/run_01` through `run_10` in WSL.

## Results

| Trial | Integrated pass | Marker error (mm) | Release error at 2 wall s (mm) | Arm mission wall time (s) | Grasp corrections | Placement corrections |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 01 | Yes | 2.661 | 2.057 | 97.81 | 1 | 1 |
| 02 | Yes | 0.648 | 1.107 | 81.32 | 2 | 1 |
| 03 | Yes | 0.791 | 1.051 | 83.68 | 2 | 1 |
| 04 | Yes | 2.530 | 1.658 | 84.31 | 2 | 1 |
| 05 | Yes | 4.080 | 2.884 | 81.80 | 2 | 1 |
| 06 | Yes | 1.943 | 1.154 | 87.96 | 1 | 1 |
| 07 | Yes | 2.182 | 1.824 | 83.22 | 2 | 1 |
| 08 | Yes | 2.342 | 1.019 | 82.67 | 2 | 0 |
| 09 | Yes | 1.806 | 1.334 | 80.05 | 2 | 0 |
| 10 | Yes | 1.520 | 1.883 | 82.91 | 2 | 1 |

All ten runs exited successfully and passed the integrated, transit, worksite hold, visual lock, current delivery, release, and fixed-marker checks. No failure phase occurred.

- Success: **10/10** for this fixed scenario.
- Marker error: mean **2.050 mm**, median **2.062 mm**, range **0.648–4.080 mm**.
- Release error at two wall seconds: mean **1.597 mm**, range **1.019–2.884 mm**.
- Arm mission wall time: mean **84.57 s**, median **83.07 s**, range **80.05–97.81 s**. This excludes environment startup and vehicle transit.
- Grasp alignment correction occurred in all runs; placement contact correction occurred in 8/10 runs.

The 30% setting passed this ten-run fixed-condition test. These results do not establish success at other ball positions, water-current directions or speeds, or on physical hardware. Placement still often requires a correction, so the successful result reflects the complete feedback workflow rather than an uncorrected first placement plan.
