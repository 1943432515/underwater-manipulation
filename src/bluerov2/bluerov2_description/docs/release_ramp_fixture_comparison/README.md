# Fixed-wrist release comparison

The fixture ran in domain 168 at the wrist pose left by trial 12. The arm was held stationary. Each fixture spawned the sphere at a specified wrist-relative point, checked fresh target truth and verified sustained bilateral contact. The release order was immediate, 0.8 s ramp, 0.8 s ramp, immediate. Each setup has two samples per release rate. No Gazebo attachment was used.

| Initial sphere center in wrist frame | Immediate opening | 0.8 s simulated ramp |
| --- | ---: | ---: |
| Nominal `[0, 0, .185]` m | 0.473, 0.318 mm | 0.105, 0.063 mm |
| Trial 12 offset `[-.003854, -.000179, .179327]` m | 0.010, 0.028 mm | 12.957, 0.272 mm |

Values are world displacement one simulated second after the last recorded jaw contact. Position is interpolated from source-time truth. The last recorded contact is a separation proxy. These values are distinct from the full mission's base-frame error at two wall seconds. Regrasping at a specified position does not recreate the exact preload or contact history of a transported sphere.

The ramp reduced the already small drift in both nominal repeats. One offset ramp repeat showed a much larger drift while the other did not. Both offset immediate releases remained below 0.03 mm in this fixture. This demonstrates a configuration-dependent release risk, not a universal effect of slower motion. Trial 12 also drifted substantially during ramp release. The immediate option remains the default. The next full comparison should retain immediate opening and seek more position margin before release, while separately measuring the same source-time window.

The traces include contact normals, jaw angles and independently observed target truth. Extract `trace.zip` under the corresponding fixture folder to rerun `measure_contact_release.py <folder> --fixture`.
