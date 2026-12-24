"""Joint speed limit during a takeover, relaxed until the arm has caught up."""
import numpy as np


class ApproachLimit:
    """A slow TCP path can still need fast joints near a singular pose.

    After the blend the limit rises, so a moving hand is not lagged for long.
    """
    RELAX = 0.8  # rad/s per second
    NEAR = 0.2  # rad. A larger remaining distance keeps the slow limit.

    def __init__(self, speed_rps):
        self.speed = float(speed_rps)
        self.last = {}
        self.extra = {}

    def apply(self, target, measured, approaching, dt):
        """approaching: (left, right) flags. Sides that are not engaged pass None."""
        out = np.array(target, dtype=float)
        half = len(out) // 2
        for side, active in enumerate(approaching):
            part = slice(side * half, (side + 1) * half)
            if active is None or (not active and side not in self.last):
                self.last.pop(side, None)
                self.extra.pop(side, None)
                continue
            last = self.last.get(side, np.asarray(measured, dtype=float)[part])
            change = out[part] - last
            relax = not active and np.max(np.abs(change)) < self.NEAR
            self.extra[side] = self.extra.get(side, 0.) + self.RELAX * dt if relax else 0.
            largest, step = np.max(np.abs(change)), (self.speed + self.extra[side]) * dt
            if largest > step:
                out[part] = last + change * (step / largest)
            elif not active:
                self.last.pop(side)
                continue
            self.last[side] = out[part].copy()
        return out.tolist()

    def caps(self, dt):
        """Largest joint step per side while a takeover is limited, else None."""
        return [(self.speed + self.extra.get(side, 0.)) * dt if side in self.last else None for side in (0, 1)]

    def follow(self, target):
        """Continue from what was finally sent after later stages changed it."""
        half = len(target) // 2
        for side in self.last:
            self.last[side] = np.array(target[side * half:(side + 1) * half], dtype=float)
