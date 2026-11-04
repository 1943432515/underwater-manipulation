# Trial 13: default jaw opening and capture-time TF fix

Revision 564e041. Same running world and candidate sphere_conic detector (verified before trial 12 and unchanged). Reset target world [1.54, .05, -1.15]. Task uses only explicit wrist roll pi/2; jaw_open_angle omitted, exercising corrected default .35 rad. This is a new full reset and mission, not continuation of failed trial 12.

Reset and task exited 0. Pregrasp 686 points, grasp 111, place 99. Fresh grasp alignment about 4 mm; estimated executed placement center error .6 mm. Independent observer saw attached then detached, release error .387 mm, about 2 s later 1.498 mm (truth Pose streams paired by reception, not source timestamps). Final independent scene audit shows no attachments and a world target. This proves this trial's workflow, not a general success rate or physical frictional grip.

Trace has 3989 target samples, 371 sparse images and 2 grasp events. Portable analyze_approach.py reproduces received-wall-time-window displacement and jaw ranges from raw JSONL. Trace starts before reset, so task windows are essential. Images are in approach_images.zip; hashes.json covers all other archive files. No contact sensor was added. TF catch-up regression passed before this full run; this success does not assert the timing race was forced during the full run.

Together with trial 11, two lateral positions have completed candidate-model, sufficiently-open-jaw workflows. Trial 12's initialization failure remains recorded. A common frozen multi-position evaluation and clean-start reproduction remain necessary before promoting the candidate to main.
