# Vehicle transit and pitch hold diagnostic

The existing ROS 2 pose-hold node was commanded to translate the unloaded BlueROV2 by −0.10 m along world x in the calm Gazebo world. The diagnostic required independent Gazebo truth within 15 mm and 5 degrees of the command for two simulated seconds before issuing the return leg. Position truth is unstamped and is checked for receipt freshness. The original pose offset is restored on failure. No robot model or controller gains were changed.

| Configuration | Last staging position error | Last orientation error | Gate |
| --- | ---: | ---: | --- |
| Arm extended after trial 16 | 0.448 mm | 8.420 degrees | Failed |
| Arm reset to `[0, 3, -1.57, 0.01]` rad | 0.157 mm | 8.395 degrees | Failed |

Translation worked in both runs, and the orientation gate prevented the scripted return leg. The offset restoration command still returned the controller target to the original reference. `vehicle_transit_01.json` is the first attempt, before adding recorded telemetry.

The thruster-only static allocation matrix from `urdf/thrusters.xacro` has rank five. Adding a pure pitch torque column raises it to six. Horizontal thrusters share the same z plane and vertical thrusters share the same x coordinate, so pitch torque is coupled to longitudinal and vertical force. This explains why independent regulation of the level pitch reference cannot be assumed. The geometry calculation does not identify the source of the equilibrium pitch. Trimming the modeled vehicle and testing control around the resulting equilibrium are separate from verifying the manipulation trajectory time limit.
