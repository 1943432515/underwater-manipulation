# Target-position comparison — 2026-11-14

## Protocol

Twenty headless trials used the same source revision (`2e338a2649adb2fc1110097fcfbcec1103e2288b`), build, camera tilt (0.147 rad), zero camera noise, zero current, grasp correction gain (0.75), and jaw opening (0.42 rad). The target world X and Z coordinates stayed at (1.54, -1.15) m. Ten trials at Y=0.00 m and ten at Y=0.10 m were interleaved. Each used a fresh ROS domain, Gazebo partition, and output directory. No failed trial was replaced or retried. All twenty `configuration.json` files were checked: excluding target Y and run isolation identifiers, they contain one distinct source revision and task configuration.

The prior fixed-target batch at Y=0.05 m used the same source revision and task parameters. It was run on 2026-11-13, so the three-group comparison is descriptive; only the Y=0.00 and Y=0.10 groups were interleaved in one batch.

## Three-position results

| Target Y (m) | Integrated passes | Failure stage | Mean two-second error among accepted trials |
| ---: | ---: | --- | ---: |
| 0.00 | 0/10 | 10 early contacts before grasp | Not available |
| 0.05 | 9/10 | 1 release-truth sampling coverage failure | 1.674 mm |
| 0.10 | 9/10 | 1 release-truth sampling coverage failure | 1.716 mm |

At Y=0.10 m, all ten pick-and-place workflows completed. The one integrated failure was run 09: its release sampling gap was 159.568 ms, above the unchanged 150 ms limit. Its interpolated two-second position error was 0.598 mm, but this is not counted as an accepted placement. The nine accepted errors ranged from 0.567 to 2.332 mm. The release tolerance was 6 mm.

At Y=0.00 m, all ten missions stopped with `Unexpected target contact during open-gripper approach`. Gazebo contact evidence shows that the sphere already overlapped the arm/gripper geometry during initialization, before approach motion. The first contact in every Y=0.00 trial involved the Alpha 5 wrist/jaw-root collision proxies with approximately 20.07–20.20 mm maximum penetration depth. In all ten Y=0.10 trials, first target contact appeared during normal jaw closing. Thus Y=0.00 m is an invalid starting geometry for the current reset/stow pose. The 0/10 outcome should not be interpreted as a general motion-planning success rate for a collision-free Y=0.00 task.

## Y=0.10 m per-run record

| Run | Integrated result | Two-second release error (mm) | Note |
| ---: | --- | ---: | --- |
| 01 | Pass | 2.170 | — |
| 02 | Pass | 2.123 | — |
| 03 | Pass | 0.864 | — |
| 04 | Pass | 2.332 | — |
| 05 | Pass | 2.058 | — |
| 06 | Pass | 1.388 | — |
| 07 | Pass | 0.567 | — |
| 08 | Pass | 1.991 | — |
| 09 | **Fail** | 0.598* | Release sampling coverage |
| 10 | Pass | 1.953 | — |

\* Run 09's estimated error is shown for diagnosis but excluded from the accepted-error statistics.

## Evidence and next engineering step

The local batch directory contains `manifest.json`, `summary.json`, `progress.log`, the per-run logs, and 20 independent run directories with `analysis.json`, trajectory evidence, and raw contact/truth traces. `check_initial_contacts.py` reports each run's first physical contact. The prior Y=0.05 m evidence is in `output/repeatability_fixed_20261113/`.

The next engineering step is to choose and verify a collision-free arm stow/reset pose for Y=0.00 m before repeating that position. This must be a new, clearly identified version and a new experiment; the 20 frozen trials above remain unchanged. The batch's leftover Gazebo process was stopped after completion, and a final process check found no simulation or controller process running.

