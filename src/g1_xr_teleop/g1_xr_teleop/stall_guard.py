"""Detect an arm that is pushed but does not move, for example against an object."""
import numpy as np


class StallGuard:
    """Relax a joint group to its measured pose after a sustained stall.

    It stays relaxed until the grip is released. The controller already bounds the
    push, so this limits how long an unseen contact is loaded.
    """

    def __init__(self, lead_rad=.045, speed_rps=.04, seconds=1.5):
        self.lead, self.speed, self.seconds = lead_rad, speed_rps, seconds
        self.since = [None, None]
        self.held = [None, None]
        self.message = ""

    def apply(self, target, measured, velocity, enabled, now):
        self.message = ""
        out = np.array(target, dtype=float)
        measured, velocity = np.asarray(measured, dtype=float), np.asarray(velocity, dtype=float)
        half = len(out) // 2
        for side, name in enumerate(("Left", "Right")):
            part = slice(side * half, (side + 1) * half)
            if not enabled[side]:
                self.since[side] = self.held[side] = None
                continue
            if self.held[side] is not None:
                out[part] = self.held[side]
                continue
            pushed = np.abs(out[part] - measured[part]) > self.lead
            if not np.any(pushed & (np.abs(velocity[part]) < self.speed)):
                self.since[side] = None
            elif self.since[side] is None:
                self.since[side] = now
            elif now - self.since[side] > self.seconds:
                joint = int(np.argmax(pushed & (np.abs(velocity[part]) < self.speed)))
                self.held[side] = measured[part].copy()
                self.message = (f"{name} arm is blocked or overloaded at joint {joint + 1} and was relaxed. "
                                "Release that grip, check for contact, then grip again")
                out[part] = self.held[side]
        return out.tolist()
