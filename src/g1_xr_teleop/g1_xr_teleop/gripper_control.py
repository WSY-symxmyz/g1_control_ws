"""Position control for one Dex1-1 jaw pair (angles in radians)."""

import math


class GripperControl:
    OPEN = 5.40
    SPEED = 0.90
    MAX_LEAD = 0.18
    FEEDBACK_TIMEOUT = 0.25

    def __init__(self):
        self.position = None
        self.feedback_time = -math.inf
        self.command = None
        self.last_tick = None
        self.desired = None

    def feedback(self, position, now):
        if not math.isfinite(position) or not -0.18 <= position <= self.OPEN + 0.18:
            self.feedback_time = -math.inf
            return
        self.position = position
        self.feedback_time = now

    def step(self, now, opening):
        """opening is a fraction, or None to keep the last bounded command."""
        dt = 0.0 if self.last_tick is None else min(0.1, max(0.0, now - self.last_tick))
        self.last_tick = now
        self.desired = None
        if now - self.feedback_time > self.FEEDBACK_TIMEOUT:
            self.command = None
            return None
        if self.command is None:
            dt = 0.0
            self.command = min(self.OPEN, max(0.0, self.position))
        if opening is not None and math.isfinite(opening) and 0.0 <= opening <= 1.0:
            self.desired = self.OPEN * opening
            step = self.SPEED * dt
            next_q = self.command + max(-step, min(step, self.desired - self.command))
            lower = max(0.0, self.position - self.MAX_LEAD)
            upper = min(self.OPEN, self.position + self.MAX_LEAD)
            self.command = min(upper, max(lower, next_q))
        return self.command


def requested_openings(sample, now, timeout, threshold):
    if sample is None:
        return None, None
    stamp, left_trigger, left_squeeze, right_trigger, right_squeeze, stop = sample
    if stop or stamp <= 0 or not 0 <= now - stamp <= timeout:
        return None, None

    def opening(trigger, squeeze):
        if 0 <= trigger <= 1 and 0 < squeeze <= 1 and squeeze >= threshold:
            # Raw WebXR pull depth: released = 0, fully pressed = 1.
            return 1.0 - trigger
        return None

    return opening(left_trigger, left_squeeze), opening(right_trigger, right_squeeze)
