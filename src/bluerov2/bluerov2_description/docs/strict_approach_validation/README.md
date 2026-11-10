# Strict physical approach collision permissions

Physical mode now claims perception scene ownership before any arm motion, drains old world updates, and forbids target-to-gripper collision in the approach ACM. Existing unrelated collision entries are preserved. At confirmed closure, allowed carrying contacts are enabled atomically with the MoveIt payload transfer. Successful release returns perception ownership. Failure while no payload is loaded restores default permissions and releases scene ownership; loaded failures retain ownership for explicit recovery.

Fresh unexpected target/robot contact during open-gripper approach cancels the current action. Physical alignment error over 20 mm fails before a corrective chase; this addresses trial02's 170 mm correction. Logical baseline behavior remains separate.

Twelve regression files passed. Additional live MoveIt replay used a trial02 recorded root-contact state and received target pose: permissive ACM judged it valid, strict ACM judged it invalid with target/right-jaw collision. This proves permission enforcement on that replayed state, not trajectory-level success. The replay mutated only planning scene state, then restored it; no simulated entity or robot motion command was issued. A fresh full physical trial remains required.

replay_original.py retains local paths as provenance. Received joint/target data are not exactly source synchronized. No placement accuracy result is inferred from collision replay.
