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
        touched = {self.matching_finger(a, b) for a, b in collision_pairs} - {None}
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

    def matching_finger(self, collision1, collision2):
        a, b = collision1.split('::'), collision2.split('::')
        for target, other in ((a, b), (b, a)):
            if (target[0] == self.target and len(other) >= 3
                    and other[0] == self.robot_model and other[1] in self.fingers):
                return other[1]
        return None

    def estimate_sphere_center(self, contacts, radius):
        """Find agreeing centers one radius along the two surface normals."""
        samples = {finger: [] for finger in self.fingers}
        for contact in contacts:
            finger = self.matching_finger(contact.collision1.name, contact.collision2.name)
            if finger is None or len(contact.positions) != len(contact.normals):
                continue
            for point, normal in zip(contact.positions, contact.normals):
                position = (point.x, point.y, point.z)
                direction = (normal.x, normal.y, normal.z)
                length = math.hypot(*direction)
                if not all(math.isfinite(v) for v in position) or not 0.9 <= length <= 1.1:
                    continue
                step = tuple(radius * v / length for v in direction)
                for sign in (-1.0, 1.0):
                    center = tuple(p + sign * v for p, v in zip(position, step))
                    samples[finger].append((position, center))
        left, right = samples.values()
        best = None
        for pa, ca in left:
            for pb, cb in right:
                if math.dist(pa, pb) < radius:
                    continue  # Near-coincident points do not constrain a center.
                residual = math.dist(ca, cb)
                if residual <= 0.002 and (best is None or residual < best[0]):
                    best = residual, tuple((a + b) / 2.0 for a, b in zip(ca, cb))
        return best
