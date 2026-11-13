# Release sampling follow-up — 2026-11-13

The fixed-target batch had one integrated failure in run 09. The robot completed pick and place, and the interpolated two-second position error was 1.505 mm. The release evaluator rejected the trial because the maximum reception-time gap was 152.275 ms, above its unchanged 150 ms limit. That largest gap occurred from 1.153872 s to 1.306147 s after release. Run 10 passed with a 127.576 ms maximum gap.

The first eight runs had 770–851 accepted release samples within two wall seconds and maximum gaps of 83.144–101.291 ms. Runs 09 and 10 had 485 and 531 samples, respectively. The separate source-stamped truth stream retained 50–52 ms maximum *simulation-time* gaps across all ten runs. This contrast points to a transient loss of wall-time sampling throughput or scheduling regularity, but the saved logs cannot distinguish a Gazebo wall-time slowdown, ROS delivery delay, or observer scheduling delay.

To test whether the Windows-mounted output location explained the problem, two more trials used the same source code and task parameters, with only output location changed:

| Output location | Integrated result | Release samples in 2 s | Max reception gap | Two-second position error |
| --- | --- | ---: | ---: | ---: |
| WSL ext4 | Pass | 770 | 97.384 ms | 1.404 mm |
| Windows mount (`/mnt/c`) | Pass | 839 | 87.042 ms | 1.787 mm |

These single paired trials do not show a repeatable output-location effect. No acceptance threshold or task-control code was changed. The original 9/10 result remains unchanged, with run 09 counted as failed. The next experiment can keep the same evaluator and report measurement-coverage failures separately from physical placement failures; if the gap recurs frequently, instrument base, target, and executor callback timing before changing the recorder.

Raw evidence for the paired trials is saved locally in `output/gap_diagnostic_ext4_20261113_01/` and `output/gap_diagnostic_windows_20261113_01/` in the desktop thesis workspace. The ext4 trial was executed on WSL ext4 and copied there only after completion.

