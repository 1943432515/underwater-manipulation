# Trial 12: capture-time TF readiness race

Revision ff14fdf, sphere_conic detector verified at runtime, target world [1.54, .05, -1.15]. Task jaw_open_angle omitted to exercise default .35 rad.

Reset succeeded. Mission exited 1 before any planned arm motion or grasp event: selected image stamp 11335.100 exceeded latest buffered TF 11334.959. Readiness had passed for an earlier image. The blocking TF lookup then prevented the same executor from ingesting incoming TF. No attach/release occurred; no release truth file was produced. This is a failed workflow, not a placement result.

Fix: freeze selected image, attempt zero-timeout capture-time transform and spin callbacks between attempts, bounded by one wall second and the existing image freshness gate. Never substitute latest TF. Regression checks cover catch-up with a newer detection arriving and rejection when the frozen image expires. The archived trace begins before reset and includes previous-trial state.
