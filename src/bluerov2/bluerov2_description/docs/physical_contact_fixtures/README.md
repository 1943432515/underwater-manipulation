# Physical jaw/target contact fixtures

## Scope and configuration

After clean-start trial 15, added a read-only target contact sensor for its existing sphere collision, and a separate ROS-Gz Contacts diagnostic bridge. The world already loads the Gazebo Contact system. Sphere dimensions, inertia, friction, jaw collision geometry and task grasp center were unchanged. Package rebuilt successfully; model passed `gz sdf -k`. Sensor definition follows the installed Gazebo contact_sensor.sdf example and https://gazebosim.org/docs/harmonic/sensors/.

Experiments use ROS_DOMAIN_ID=168, GZ_PARTITION=candidate_clean_repro, the robot's final place posture. Explicit TF placement of the test sphere is a diagnostic fixture, not camera-based grasping. Scripts never send an attach command and abort if an attached event arrives. Initial scene is checked for no attachment. Fixture 03 additionally has an independent final scene audit with attached=[] and target in world. Startup contacts in fixture 03 come from fixture 02 ending closed; exclude initializing/prepare phases from new-motion claims.

## Results, including failure

- Fixture 01: at nominal m1 center z=.21 m, closing jaws reached about .079/.081 rad and target remained stationary; no contact messages in that phase. At candidate z=.185 m, both jaw tips contacted the sphere, closing was physically blocked at about .267/.269 rad, with 4134 contact pairs in closing. Positive control demonstrates contact pipeline worked; sensor emits event messages here, not periodic empty heartbeats. Absence alone remains insufficient for a general negative claim.
- Fixture 02: preparation/closing succeeded but JSON serialization of a ROS array failed before the action was sent. Retained failed summary, raw trace and original script. Left the sphere gripped. No transport success is attributed to this run.
- Fixture 03: fixed serialization by converting commanded positions to list, opened and respawned the fixture, then closed at .185 m. Requested axis_d +.15 rad over 5 simulated seconds, keeping other arm joints fixed. Direct trajectory action SUCCEEDED with error_code 0. This is a limited diagnostic trajectory, not collision-planned autonomous manipulation. Sphere world displacement 45.154 mm, measured before/after relative-to-m1 shift .157 mm, after a settling hold. TF and truth use latest received samples, not exact source-time pairing. During motion, 4998 distinct source-stamped messages (5.005 s span) each show contacts with both jaw tips. Final independent scene has no attachments.

This provides local physical carrying evidence without logical attachment. It does not yet validate vision-driven approach, collision-aware full transport, repeated reliability, release accuracy, or force-limited realistic grip. Simulated median contact force magnitude around 24 N and transient maximum about 30 N are model outputs, not calibrated hardware values. Current task's .08-rad convergence gate would reject this blocked physical closure; integration must use sustained verified target-to-both-jaw contact and appropriate slip/failure checks instead. The nominal virtual grasp link and task offset must be reconciled with the contact region before a full task run.

## Reproduction and evidence

All raw JSONL traces are losslessly compressed as trace.zip with entry trace.jsonl. Read-only portable analysis:

```bash
python3 analyze_contact_fixture.py --trace fixture_03/trace.zip --output /tmp/contact_summary_new.json
```

Original run scripts (with normalized line endings) are retained as provenance with local workspace/output paths. Do not execute them unchanged on another machine; they command jaw motion, respawn the sphere, and fixture 03 moves one arm joint. Bridge launch is `ros2 launch bluerov2_description contact_diagnostics.launch.py` after sourcing ROS/workspace. Adding the sensor takes effect only on a newly spawned target. Default full-task perception and grasp-offset parameters remain unchanged.
