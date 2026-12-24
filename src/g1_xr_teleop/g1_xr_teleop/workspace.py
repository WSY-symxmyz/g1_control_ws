"""Optional TCP box. Off by default: the IK keeps to the joint limits by itself.

Useful to keep the hands out of an area with objects the model does not know.
"""
import numpy as np

# Pelvis frame, metres. y is measured outward from the midline on each side.
LOWER = np.array([.10, .06, -.25])
UPPER = np.array([.42, .42, .35])
# "wide" leaves the body to the contact guard and allows a straight or raised arm.
BOXES = {"none": (np.full(3, -np.inf), np.full(3, np.inf)),
         "first": (LOWER, UPPER),
         "wide": (np.array([.08, -.06, -.25]), np.array([.55, .45, .65]))}


class Workspace:
    def __init__(self, lower=LOWER, upper=UPPER):
        self.lower, self.upper = np.asarray(lower, float), np.asarray(upper, float)
        self.message = ""
        self.hands = [None, None]   # Requested positions before the limit
        self.outside = [False, False]

    def clamp(self, poses):
        """Limit left and right targets. message is set once per excursion."""
        out, self.message = [], ""
        self.hands = [None if p is None else p[:3, 3].tolist() for p in poses]
        for i, (pose, sign) in enumerate(zip(poses, (1., -1.))):
            if pose is None:
                out.append(None)
                continue
            p = pose[:3, 3] * [1., sign, 1.]
            limited = np.clip(p, self.lower, self.upper)
            excess = float(np.linalg.norm(p - limited))
            if excess > .02 and not self.outside[i]:
                self.outside[i] = True
                self.message = f"{('Left', 'Right')[i]} hand is outside the allowed box. The arm stops at its edge"
            elif excess < .005:
                self.outside[i] = False
            result = pose.copy()
            result[:3, 3] = limited * [1., sign, 1.]
            out.append(result)
        return out
