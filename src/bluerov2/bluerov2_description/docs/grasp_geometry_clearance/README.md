# Nominal target/jaw collision geometry audit

Read-only diagnostic after clean-start trial 15. It reads actual installed Reach description XML, follows the fixed m1 -> jaw mount translation .09975 m and the two x-axis jaw rotations, and computes sphere-to-oriented-box separation for all six jaw collision boxes. Zero-RPY and x-axis assumptions are asserted. This is not a full robot collision analysis or contact-force simulation.

For the nominal task center m1 [0,0,.21] m, radius .015 m:

| Jaw angle | Minimum sphere surface clearance |
| --- | --- |
| 0 | +3.350 mm |
| .08 (current close command) | +1.975 mm |
| .35 (current open command) | +14.632 mm |

Positive values prove separation from these collision proxies at the exact nominal center. A zero-angle independent check: tip maximum m1 z is .09975 + .0069 + .080 + .005 = .19165 m, so center-to-box distance is .01835 m; subtract .015 m radius gives .00335 m, matching the calculation. Actual visual alignment errors may shift the ball into contact; this audit alone cannot establish whether a particular recorded trial touched a jaw.

This identifies a geometry mismatch that must be resolved before claiming intended physical grip: the nominal sphere is beyond the contact region even at the close command. Completed logical-attachment workflows remain valid as integration results, not friction-grasp validation.

A diagnostic center m1 [0,0,.185] m has +6.359 mm clearance at .35 rad and overlap by .25 rad (reported signed separation -1.430 mm; not penetration depth). This is only a candidate contact region. Do not simply change the grasp offset and rerun: virtual grasp link, alignment, collision checking, controller stopping conditions and attachment gating must remain consistent. With a real object blocking closure, reaching the unloaded .08 rad target is not a valid grasp requirement. Dynamic contact evidence and failure recovery are still required.

Reproduce after sourcing ROS and workspace:

```bash
python3 audit_sphere_jaw_clearance.py --output /tmp/jaw_nominal_new.json
python3 audit_sphere_jaw_clearance.py --center 0 0 0.185 --output /tmp/jaw_candidate_new.json
```

Run from this document directory, using unused output paths. Input source hashes are retained separately. No robot geometry, task defaults or runtime state changed in this audit.
