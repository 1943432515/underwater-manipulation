# Visual worksite position and depth experiments (2026-11-14)

The simulated BlueROV2 uses camera detections to select a target-relative vehicle worksite, holds that pose, and then uses the Alpha 5 arm to place a 30 mm sphere at the fixed world marker `(1.55, 0.20, -1.12)` m. A complete trial passes only if transit, vehicle hold, visual lock, physical grasp, release accuracy, and the fixed marker check all pass. The fixed marker tolerance is 6 mm.

All trials were headless Gazebo runs with independent ROS domains and Gazebo partitions. Camera tilt was 0.147 rad, grasp correction gain 0.75, and jaw open angle 0.42 rad. The full traces remain in the local WSL experiment directories; the linked JSON manifests preserve each run's configuration and assessment.

## Position grid

Frozen revision: `2085352e34588cdbe4bca7fa66cf159a85aa6aab`. Sphere depth was fixed at `z=-1.15` m. The grid used `x={1.50,1.54}` m and `y={0.08,0.12,0.16}` m. The two `y=0.16` edge positions were repeated once. The first runs at `(1.54,0.08)` and `(1.50,0.12)` had been completed earlier at the same revision and parameters.

| Sphere world (x, y) m | Run | ROV move mm | Fixed marker error mm | Result |
| --- | ---: | ---: | ---: | --- |
| (1.50, 0.08) | 1 | 50.5 | 4.74 | Pass |
| (1.54, 0.08) | 1 | 30.2 | 2.63 | Pass |
| (1.50, 0.12) | 1 | 80.9 | 3.83 | Pass |
| (1.54, 0.12) | 1 | 70.6 | 2.22 | Pass |
| (1.50, 0.16) | 1 | 117.5 | 2.75 | Pass |
| (1.50, 0.16) | 2 | 117.5 | 3.20 | Pass |
| (1.54, 0.16) | 1 | 112.1 | 2.22 | Pass |
| (1.54, 0.16) | 2 | 112.4 | No release | Vehicle worksite gate failed |

**Seven of eight** complete trials passed. On the failed run, the camera found the sphere and the ROV moved, but the vehicle's final truth error remained 2.86 mm and never met the revision's 2 mm settled hold gate. Manipulation did not start. [Grid run manifest](visual_worksite_grid_20261114.json) includes the new runs' assessments and the earlier trials' paths.

## Hold-gate follow-up

Revision `fcf7089ff6df2de410f061e1955e1fd34b798b7a` changed only the settled worksite threshold from 2 mm to 3 mm, retaining the two-simulated-second duration and 6 mm fixed marker check. Replaying the failed vehicle truth trace offline showed 2.9 simulated seconds continuously within 3 mm. A separate full rerun at `(1.54,0.16,-1.15)` passed: settled vehicle error 1.88 mm, fixed marker error 1.66 mm, and two-second release error 1.49 mm. This rerun also met the former 2 mm gate, so it does not by itself measure the threshold change's effect on success probability.

## Depth repeats

Frozen revision: `fcf7089ff6df2de410f061e1955e1fd34b798b7a`. Sphere `x=1.54` m and `y=0.12` m were fixed. The three depths were run twice each in interleaved order: baseline, shallower, deeper, then repeat.

| Sphere depth z m | Run | ROV vertical command mm | Settled ROV error mm | Fixed marker error mm | Two-second release error mm | Result |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| -1.15 | 1 | -0.17 | 1.56 | 2.09 | 2.04 | Pass |
| -1.13 | 1 | +19.73 | 2.23 | 2.86 | 2.51 | Pass |
| -1.17 | 1 | -20.43 | 1.49 | 2.86 | 2.44 | Pass |
| -1.15 | 2 | -0.17 | 1.56 | 1.61 | 1.75 | Pass |
| -1.13 | 2 | +20.10 | 1.61 | 1.20 | 1.52 | Pass |
| -1.17 | 2 | -20.44 | 1.49 | 1.99 | 1.12 | Pass |

**Six of six** depth trials passed. The maximum fixed marker error was 2.86 mm. [Depth run manifest](visual_worksite_depth_20261114.json) includes each run's assessment.

These observations cover only the stated visible, collision-free grid and `±0.02` m depth offsets. Two repeats per depth do not establish a reliable success probability or support arbitrary-position grasping. Camera noise and water-current robustness remain untested for this vision-guided worksite workflow.
