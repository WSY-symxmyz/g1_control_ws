"""Frozen operator frame. Maps tracking-space controller poses to robot targets.

After calibration the head pose is not used, so head motion cannot move a target.
"""
import math

import numpy as np

# OpenXR (x right, y up, -z forward) to robot (x forward, y left, z up).
BASIS = np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])


def change_basis(pose):
    out = np.eye(4)
    out[:3, :3] = BASIS @ pose[:3, :3] @ BASIS.T
    out[:3, 3] = BASIS @ pose[:3, 3]
    return out


def angle(rotation):
    return math.acos(max(-1., min(1., (np.trace(rotation) - 1) / 2)))


def heading(rotation):
    """Yaw-only rotation whose x axis follows the given robot-basis rotation."""
    x, y = rotation[0, 0], rotation[1, 0]
    n = math.hypot(x, y)
    if n < .3:
        raise ValueError("Look straight ahead")
    c, s = x / n, y / n
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


class OperatorFrame:
    """Operator pose at calibration: upper arms down, elbows at 90 degrees,
    controllers held as forward-pointing gripper handles. It corresponds to the
    robot TCPs at zero joint angles. `neutral` is their position on the midline,
    shared or per side. One lateral center keeps the distance between the hands.
    """

    HAND_REACH = .25    # m the hands may differ from a measured wear profile

    def __init__(self, neutral=(.343, 0., .095), wear=None):
        """wear: WearProfile of a headset hanging on the neck. None: worn on the head."""
        self.wear = wear
        self.neutral = np.broadcast_to(np.asarray(neutral, dtype=float), (2, 3)).copy()
        self.clear("not calibrated")

    def clear(self, reason):
        self.reason = reason
        self.yaw = None
        self.center = np.zeros(3)
        self.head = None
        self.hand = [np.eye(3), np.eye(3)]
        self.calibrated = False

    def _body(self, headset):
        """Body rotation from the headset rotation."""
        return headset if self.wear is None else headset @ self.wear.tilt.T

    def set_heading(self, head):
        """Direction only, for relative mode. Targets have no absolute meaning."""
        self.yaw = heading(self._body(change_basis(head)[:3, :3]))

    def calibrate(self, heads, lefts, rights):
        """Use a still window of tracking-space poses. Raise ValueError to reject."""
        window = [np.array([change_basis(p) for p in side]) for side in (heads, lefts, rights)]
        for name, poses in zip(("head", "left hand", "right hand"), window):
            if np.max(np.ptp(poses[:, :3, 3], axis=0)) > (.03 if name == "head" else .015):
                raise ValueError(f"Keep the {name} still")
            if max(angle(poses[0, :3, :3].T @ p[:3, :3]) for p in poses) > math.radians(6):
                raise ValueError(f"Keep the {name} still")
        head, left, right = [p[len(p) // 2] for p in window]
        body = self._body(head[:3, :3])
        yaw = heading(body)
        if math.degrees(math.asin(min(1., abs(body[2, 0])))) > 35:
            raise ValueError("Keep the head level" if self.wear is None else
                             "The headset hangs differently than measured. Adjust it, or run quest_wear_setup.sh")
        l, r = [yaw.T @ (p[:3, 3] - head[:3, 3]) for p in (left, right)]
        if not .12 < l[1] - r[1] < .9:
            raise ValueError("Hold the left hand on the left, about shoulder width apart")
        if abs(l[0] - r[0]) > .15 or abs(l[2] - r[2]) > .15:
            raise ValueError("Hold both hands at the same height and distance")
        if self.wear is not None:
            if np.linalg.norm((l + r) / 2 - self.wear.hands) > self.HAND_REACH:
                raise ValueError("Hands are not where they were measured for the neck position. "
                                 "Take the calibration pose, or check --wear")
        elif not (.1 < (l[0] + r[0]) / 2 < .8 and -.9 < (l[2] + r[2]) / 2 < -.1):
            raise ValueError("Hold both hands in front of the body, below the head")
        self.yaw = yaw
        self.center = (left[:3, 3] + right[:3, 3]) / 2
        self.head = head[:3, 3].copy()
        self.hand = [(yaw.T @ p[:3, :3]).T for p in (left, right)]
        self.calibrated = True
        self.reason = ""

    def targets(self, left, right):
        """Wrist poses in the robot base frame, before the tool half turn."""
        if self.yaw is None:
            return None, None
        result = []
        for pose, offset, neutral in zip((left, right), self.hand, self.neutral):
            p = change_basis(pose)
            out = np.eye(4)
            out[:3, :3] = self.yaw.T @ p[:3, :3] @ offset
            out[:3, 3] = neutral + self.yaw.T @ (p[:3, 3] - self.center)
            result.append(out)
        return result

    def head_shift(self, head):
        """Forward and left head displacement since calibration, or None. Information only."""
        if not self.calibrated:
            return None
        return (self.yaw.T @ (change_basis(head)[:3, 3] - self.head))[:2]

    def snapshot(self):
        return dict(calibrated=self.calibrated, reason=self.reason,
                    yaw_deg=None if self.yaw is None else
                    round(math.degrees(math.atan2(self.yaw[1, 0], self.yaw[0, 0])), 2),
                    center=self.center.round(4).tolist(),
                    grip_tilt_deg=[round(math.degrees(angle(r)), 1) for r in self.hand])
