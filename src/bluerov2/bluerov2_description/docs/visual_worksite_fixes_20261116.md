# Worksite current and marker inspection (2026-11-16)

The frozen eight-run spatial test at revision `a47992dbc75f407dd33d3fd7e482b01e09bd8828` found two repeatable issues under camera noise `0.12` and world `+Y` current `0.1 m/s`. At sphere `(1.50,0.08,-1.15)` m, the vehicle failed the 3 mm worksite hold gate twice. At `(1.54,0.16,-1.15)` m, both tasks finished but camera mean position error was about 7 mm. The original results remain in [the spatial test report](visual_worksite_spatial_combined_20261116.md).

## Inspection

The failed vehicle truth traces reached minimum worksite errors of `4.51` and `4.45 mm` and ended at those values. Their final errors were almost entirely in world `+Y` (`4.50` and `4.44 mm`). The position controller's `Y` integral gain was `1.0`. This pattern motivated a separate gain change; it does not, by itself, prove that a particular controller term was the sole cause.

The visual-only placement cube was `80 mm` wide. Its near edge at world `y=0.16` and bottom edge at `z=-1.15` crossed the sphere at the `(1.54,0.16,-1.15)` grid point. The saved camera image shows the cyan line through the orange ball. Applying the production detector's HSV threshold and morphological opening to that image produced two orange contours of areas `809` and `276 px²`; the detector selected the larger fragment. The average camera error vector over the first affected run was approximately `(+5.13,-4.54,-1.18) mm` in world coordinates. [Before image](images/worksite_marker_before_20261116.png) and [after image](images/worksite_marker_after_20261116.png) show the marker change. Under the same contour analysis, the after image has one orange contour of `1337 px²`.

## Changes and validation

Code revision `b5892c090cc8d9559b77028057785c20eed547c9` changed only two configuration files: `Y.Ki` from `1.0` to `10.0` in `cascaded_pid.yaml`, and the visual marker cube from `80 × 80 × 60 mm` to `40 × 40 × 40 mm` in `demo_world.sdf`. The fixed placement center, 6 mm placement tolerance, 3 mm worksite gate, and two-simulated-second hold duration were unchanged. The installed configuration and world files resolve to these source files through symlinks.

Five fresh full trials were run with the same noise and current, independent ROS domains and Gazebo partitions, and no failed-run replacement:

| Sphere world (x, y) m | Run | Full task | Worksite settle error | Camera mean error | Fixed marker error | Release trace coverage |
| --- | ---: | --- | ---: | ---: | ---: | --- |
| (1.50, 0.08) | 1 | Pass | 1.52 mm | 1.01 mm | 5.72 mm | Pass |
| (1.54, 0.16) | 1 | Pass | 1.24 mm | 1.17 mm | 2.07 mm | Pass |
| (1.54, 0.12) | 1 | Pass | 1.31 mm | 1.05 mm | 2.34 mm | Pass |
| (1.50, 0.08) | 2 | Pass | 1.51 mm | 1.01 mm | 4.74 mm | Pass |
| (1.54, 0.16) | 2 | Pass | 1.19 mm | 1.09 mm | 2.49 mm | Pass |

**All five complete trials passed.** The two previously failed worksite runs now settled at about `1.5 mm`, and the two previously high camera-error runs now averaged `1.17` and `1.09 mm`. The center regression also passed. The first `(1.50,0.08)` fixed-marker result was `5.72 mm`, only `0.28 mm` below the 6 mm tolerance, so placement margin at that corner remains small.

`visual_worksite_fix_validation_20261116.json` contains all five configurations and full assessments. `visual_worksite_fix_validation_runner_20261116.py` is the exact batch orchestrator. Complete Gazebo, camera, vehicle, contact, and trajectory logs remain under `/home/qx012/worksite_fix_validation_20261116` in WSL.

These are targeted checks, not a new estimate of general reliability. The two changes were tested together; the study did not isolate the controller gain from the marker geometry in separate ablation runs. The earlier `0.161 s` release-trace sampling gap at `(1.50,0.16)` was not addressed by these changes. A wider grid and further repeats are needed before claiming robust operation across the work area.
