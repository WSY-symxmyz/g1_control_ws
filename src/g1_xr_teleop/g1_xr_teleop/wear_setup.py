"""Measure how the headset hangs on the neck, against the same pose with it on the head.

Input only. No ROS and no robot. Hold left X in the calibration pose, first with the
headset on the head, then on the neck, without moving the feet. Repeat for each round.
"""
import argparse
from collections import deque
import math
import threading
import time

import numpy as np

from . import quest_link as link
from .operator_frame import angle, change_basis, heading
from .wear_profile import WearProfile, mean_rotation, profile_path

HOLD = 1.0
TRACKED = (link.FOCUSED | link.HEAD_VALID | link.LEFT_VALID | link.RIGHT_VALID | link.HEAD_TRACKED
           | link.LEFT_TRACKED | link.RIGHT_TRACKED)


class Capture:
    """Collect a still half second while left X is held. The app clock gives the timing."""

    def __init__(self, log=print):
        self.log = log
        self.lock = threading.Lock()
        self.window = deque()
        self.since = None
        self.done = False
        self.shots = []
        self.space = None
        self.space_changes = 0

    def accept(self, s, rx, clock, new_session=False):
        del rx, clock
        with self.lock:
            if self.space is not None and s.space_generation != self.space or new_session and self.space is not None:
                self.space_changes += 1
            self.space = s.space_generation
            now = s.sample_ns * 1e-9
            poses = [link.matrix(p) for p in (s.head, s.left, s.right)]
            if s.flags & TRACKED == TRACKED and all(p is not None for p in poses):
                self.window.append((now, *poses))
            while self.window and now - self.window[0][0] > .5:
                self.window.popleft()
            if not s.buttons & link.BUTTON_X:
                self.since, self.done = None, False
                return
            self.since = self.since or now
            if self.done or now - self.since < HOLD:
                return
            self.done = True
            if len(self.window) < 15:
                self.log("  Rejected: the headset cannot see both controllers. Try again")
                return
            columns = [np.array([change_basis(p) for p in c]) for c in list(zip(*self.window))[1:]]
            for name, poses in zip(("headset", "left hand", "right hand"), columns):
                if np.ptp(poses[:, :3, 3], axis=0).max() > .02:
                    self.log(f"  Rejected: keep the {name} still. Try again")
                    return
            self.shots.append(([c[len(c) // 2] for c in columns], self.space_changes))

    def take(self):
        """Wait for the next accepted shot."""
        with self.lock:
            count = len(self.shots)
        while True:
            time.sleep(.05)
            with self.lock:
                if len(self.shots) > count:
                    return self.shots[-1]


def compare(on_head, on_neck):
    """Tilt and hand offset of one round, and how well the two hand poses agree."""
    head, l0, r0 = on_head
    device, l1, r1 = on_neck
    if math.degrees(math.asin(min(1., abs(head[2, 0])))) > 35:
        raise ValueError("look straight ahead while the headset is on the head")
    body = heading(head[:3, :3])
    line0, line1 = [body.T @ (l[:3, 3] - r[:3, 3]) for l, r in ((l0, r0), (l1, r1))]
    if min(line0[1], line1[1]) < .12:
        raise ValueError("hold the left hand on the left, about shoulder width apart")
    middle0, middle1 = [(l[:3, 3] + r[:3, 3]) / 2 for l, r in ((l0, r0), (l1, r1))]
    turn = math.degrees(math.atan2(line1[0], line1[1]) - math.atan2(line0[0], line0[1]))
    return dict(tilt=body.T @ device[:3, :3], hands=body.T @ (middle1 - device[:3, 3]),
                moved=body.T @ (middle1 - middle0), turn_deg=turn, neck=body.T @ (device[:3, 3] - head[:3, 3]))


def combine(rounds):
    tilt = mean_rotation([r["tilt"] for r in rounds])
    spread = max(math.degrees(angle(tilt.T @ r["tilt"])) for r in rounds)
    return WearProfile(tilt, np.mean([r["hands"] for r in rounds], axis=0), spread, len(rounds))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--port", type=int, default=link.PORT)
    args = parser.parse_args()
    capture = Capture()
    receiver = link.UdpReceiver(link.load_key(), capture.accept, args.port)
    rounds = []
    print("No robot is used. Stand still: do not move your feet until the end.\n"
          "Calibration pose: upper arms down, elbows at 90 degrees, controllers forward.")
    try:
        while len(rounds) < args.rounds:
            print(f"\nRound {len(rounds) + 1} of {args.rounds}\n"
                  "  1. Headset ON THE HEAD, look straight ahead. Take the pose and hold left X for 1.5 s.")
            on_head, before = capture.take()
            print("     Recorded.\n  2. Headset ON THE NECK, as you will wear it. Take the SAME pose and hold left X.")
            on_neck, after = capture.take()
            if before != after:
                print("  The headset lost its place in the room between the two steps. Repeat this round.")
                continue
            try:
                r = compare(on_head, on_neck)
            except ValueError as exc:
                print(f"  Repeat this round: {exc}.")
                continue
            print("     Recorded. Hands differ by {:.1f} cm and {:.1f} deg from step 1.".format(
                np.linalg.norm(r["moved"]) * 100, r["turn_deg"]))
            if np.linalg.norm(r["moved"]) > .12 or abs(r["turn_deg"]) > 12:
                print("  That is too much. Keep the feet still and repeat this round.")
                continue
            rounds.append(r)
    except KeyboardInterrupt:
        print("\nStopped. Nothing was saved.")
        return
    finally:
        receiver.close()
    profile = combine(rounds)
    neck = np.mean([r["neck"] for r in rounds], axis=0) * 100
    spread = np.ptp([r["neck"] for r in rounds], axis=0) * 100
    print("\nNeck position relative to the head: forward {:.1f}, left {:.1f}, up {:.1f} cm".format(*neck))
    print("Range between rounds: {:.1f}, {:.1f}, {:.1f} cm. Largest tilt difference: {:.1f} deg".format(
        *spread, profile.spread_deg))
    if profile.spread_deg > 15:
        print("The headset hung very differently between rounds. Nothing was saved. Run this again.")
        return
    print(f"Saved {profile.save(profile_path())}")


if __name__ == "__main__":
    main()
