"""How the headset sits on the operator, so a calibration means the same in every position.

On the head, the headset gives the operator's heading directly. On the neck it hangs
tilted. A profile stores that tilt and where the hands are relative to the headset in
the calibration pose, both measured against a calibration with the headset on the head.
Strap length changes the profile slightly from day to day. The hands, not the headset,
define positions, so only the heading and the posture check depend on it.
"""
import json
import os
from pathlib import Path

import numpy as np

WEAR = ("head", "neck")


def profile_path():
    base = os.environ.get("XDG_CONFIG_HOME", str(Path.home() / ".config"))
    return Path(base) / "g1_quest" / "wear_neck.json"


class WearProfile:
    def __init__(self, tilt, hands, spread_deg=0., rounds=0):
        """tilt: headset rotation in the body frame. hands: midpoint of both controllers
        relative to the headset in the body frame, in metres."""
        self.tilt = np.asarray(tilt, dtype=float)
        self.hands = np.asarray(hands, dtype=float)
        self.spread_deg, self.rounds = float(spread_deg), int(rounds)
        if self.tilt.shape != (3, 3) or np.abs(self.tilt.T @ self.tilt - np.eye(3)).max() > 1e-3 \
                or np.linalg.det(self.tilt) < 0 or self.hands.shape != (3,) or not np.isfinite(self.hands).all():
            raise ValueError("invalid headset wear profile")

    def save(self, path=None):
        path = Path(path or profile_path())
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        path.write_text(json.dumps(dict(tilt=self.tilt.tolist(), hands=self.hands.tolist(),
                                        spread_deg=self.spread_deg, rounds=self.rounds), indent=1))
        return path

    @classmethod
    def load(cls, path=None):
        path = Path(path or profile_path())
        if not path.is_file():
            raise ValueError("The neck position has not been measured. Run scripts/quest_wear_setup.sh first")
        return cls(**json.loads(path.read_text()))


def load_wear(wear):
    """None means worn on the head."""
    if wear not in WEAR:
        raise ValueError("headset_wear must be head or neck")
    return None if wear == "head" else WearProfile.load()


def mean_rotation(rotations):
    from scipy.spatial.transform import Rotation
    return Rotation.from_matrix(np.array(rotations)).mean().as_matrix()
