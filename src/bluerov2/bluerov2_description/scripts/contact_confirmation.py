"""Source-stamped, target-specific sustained bilateral contact confirmation."""
import math


class BilateralContactConfirmation:
    def __init__(self, target, fingers, hold_s=.25, max_gap_s=.05,
                 max_age_s=.2, max_wall_age_s=1., robot_model='bluerov2'):
        if not target or len(fingers)!=2 or len(set(fingers))!=2:
            raise ValueError('Need a target and two distinct finger links')
        values=[hold_s,max_gap_s,max_age_s,max_wall_age_s]
        if not all(math.isfinite(v) and v>0 for v in values):
            raise ValueError('Contact timing limits must be positive and finite')
        self.target=target
        self.robot_model=robot_model
        self.fingers=set(fingers)
        self.hold_ns=int(hold_s*1e9)
        self.max_gap_ns=int(max_gap_s*1e9)
        self.max_age_ns=int(max_age_s*1e9)
        self.max_wall_age_s=max_wall_age_s
        self.reset(0)

    def reset(self, not_before_ns):
        self.not_before_ns=not_before_ns
        self.start_ns=None
        self.last_ns=None
        self.last_wall=None

    def update(self, stamp_ns, now_ns, wall_s, collision_pairs):
        # Ignore old/repeated/future samples; none can extend confirmation.
        if stamp_ns<=self.not_before_ns or not 0<=now_ns-stamp_ns<=self.max_age_ns:
            return
        if self.last_ns is not None and stamp_ns<=self.last_ns:
            return
        touched=set()
        for a,b in collision_pairs:
            a,b=a.split('::'),b.split('::')
            for target,other in [(a,b),(b,a)]:
                if (target[0]==self.target and len(other)>=3
                        and other[0]==self.robot_model and other[1] in self.fingers):
                    touched.add(other[1])
        if touched!=self.fingers:
            self.start_ns=None
            self.last_ns=stamp_ns
            self.last_wall=wall_s
            return
        if self.start_ns is None or self.last_ns is None or stamp_ns-self.last_ns>self.max_gap_ns:
            self.start_ns=stamp_ns
        self.last_ns=stamp_ns
        self.last_wall=wall_s

    def confirmed(self, now_ns, wall_s):
        return (self.start_ns is not None and self.last_ns-self.start_ns>=self.hold_ns
                and 0<=now_ns-self.last_ns<=self.max_age_ns
                and 0<=wall_s-self.last_wall<=self.max_wall_age_s)
