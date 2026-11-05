# Physical trial 10

The preceding retained state was inspected before resetting. Both tip contacts were within about 2 µm of local z=75 mm, the proximal edge of the 10 mm tip boxes. Each tip contact also sat on its inner side face. `pre_reset_held_jaw_contact_location.json` records these source-time TF observations. They identify an edge contact, without assigning a cause for the dynamic slip.

Trial 10 ran revision `1c539d2` with wrist roll zero, retaining the 130 mm pregrasp distance, −60 mm lateral offset, 6 mm release tolerance and target `[1.54, 0.05, -1.15]` m. The pregrasp vision difference was 0.3 mm. The final approach passed planning but took 132 wall seconds, and axis B reached 1.441 rad even though the endpoint was near zero. The visual lock expired before the task could close the jaws. No transport or release result was produced.

The earlier trial 08 and 09 transport windows had under 0.01 rad total observed wrist roll variation, which is insufficient evidence to attribute their measured slip to a large wrist roll detour. This run instead demonstrates a separate planning problem, addressed in trial 11 by constraining wrist roll across the path after pregrasp. The passive wrist observer received zero usable held-object samples in trial 10, which stopped before closure.
