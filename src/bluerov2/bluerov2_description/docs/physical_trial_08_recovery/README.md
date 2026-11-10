# Trial 08 retained-grasp recovery attempt

This run used revision `acfcd89` to continue the retained planning payload from trial 08. It performed no reset or new grasp. The controller initially reported enough bilateral contact to start the handoff but lost the contact gate during the scene claim, before a correction action could be sent. The passive recorder did not collect any contact messages in the short recovery window. This is a failed recovery and provides no release result.

An initial cleanup attempt opened the jaws but could not restore the world collision pose from a newly started listener's short TF history. The follow-up removed the retained planning attachment through a scene diff and returned scene ownership to perception. It verified open jaws and no planning attachment before the next reset. This was cleanup rather than precision placement.
