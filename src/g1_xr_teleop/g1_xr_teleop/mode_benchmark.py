"""Absolute and relative teleoperation error with synthetic hand motion. Offline.

Runs the real gating, calibration, mapping, IK and dynamics on simulated time.
No ROS, network or hardware. Input is 72 Hz with 0.5 mm and 0.1 degree noise,
2 to 6 ms command delay and continuous head motion.
"""
import argparse
import csv
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from g1_changer_description import CONFIGS, grippers
from g1_mujoco_sim.core import ArmSimulation
from . import quest_link as link
from .approach_limit import ApproachLimit
from .calibration import CalibrationState
from .native_optimization_ik import NativeOptimizationIK
from .operator_frame import BASIS
from .world_input import IdentityClock, WorldStream

SIDES = ("left", "right")
ROTATION_WEIGHT = dict(absolute=.1, relative=.1)   # Launch defaults in simulation.
CASES = ("vertical", "forward", "lateral", "roll")
TAKEOVER = dict(max_distance_m=.3, speed_mps=.25, turn_rps=1., min_sec=.6,
                far_distance_m=1.2, far_speed_mps=.15)
GRIP, START, PERIOD, CYCLES = 1.8, 4., 4., 3
END = START + PERIOD * CYCLES


def motion(case, t):
    """Robot-axis displacement (m) and wrist roll (rad) of each hand."""
    u = np.sin(np.pi * (t - START) / PERIOD)**2 if START <= t < END else 0.
    move, roll = np.zeros((2, 3)), 0.
    if case == "vertical":
        move[:, 2] = .10 * u
    elif case == "forward":
        move[:, 0] = .08 * u
    elif case == "lateral":
        move[:, 1] = np.array([.08, -.08]) * u
    else:
        roll = np.radians(40) * u
    return move, roll


def hands(case, t):
    """Tracking-space hand poses. The handles are tilted as in a real grip."""
    move, roll = motion(case, t)
    tilt = Rotation.from_euler("x", -55, degrees=True)
    out = []
    for side, sign in enumerate((1, -1)):
        robot = np.array([.35, .18 * sign, 1.1]) + move[side]
        turn = Rotation.from_matrix(BASIS.T @ Rotation.from_rotvec([roll * sign, 0, 0]).as_matrix() @ BASIS)
        out.append((BASIS.T @ robot, turn * tilt))
    return out


def sample(case, t, seq, base, rng):
    ns = int((base + t) * 1e9)
    # The head keeps moving after calibration. It must have no effect.
    a = 0. if t < GRIP else np.sin(1.7 * (t - GRIP))
    head = (*(np.array([0., 1.6, 0.]) + [.05 * a, .02 * a, .05 * a]),
            *Rotation.from_euler("yx", [35 * a, 20 * a], degrees=True).as_quat())
    poses = []
    for p, r in hands(case, t):
        noise = Rotation.from_rotvec(rng.normal(size=3) * np.radians(.1))
        poses.append((*(p + rng.normal(size=3) * .0005), *(noise * r).as_quat()))
    grip = 1. if t >= GRIP else 0.
    buttons = link.BUTTON_X if .3 < t < 1.5 else 0
    return link.Sample(seq, ns, ns, ns, (0,) * 4, 1, 0, 255, buttons, head, *poses,
                       (0., 0., 0., grip), (0., 0., 0., grip))


def trial(model, mode, case, seed=42, rotation_weight=None):
    rng = np.random.default_rng(seed)
    weight = rotation_weight or ROTATION_WEIGHT[mode]
    sim = ArmSimulation(model)
    ik = NativeOptimizationIK("G1ARM5", urdf_model=model, max_output_step_rad=.16, filter_weights=(1.,),
                              regularization_weight=.001, smooth_weight=.01, rotation_weight=weight)
    neutral = np.array([[p[0, 3], 0., p[2, 3]] for p in ik.forward_kinematics(np.zeros(10))])
    stream = WorldStream(mode == "absolute", neutral=neutral)
    state = CalibrationState(mode, takeover=TAKEOVER if mode == "absolute" else None)
    limit = ApproachLimit(.6)
    flip = [side in grippers(model) for side in SIDES]
    base = time.monotonic() + 1000.   # Ahead of the wall clock. All ages use simulated time.

    def wrists(pair):
        out = [p.copy() for p in pair]
        if mode == "absolute":
            for p, f in zip(out, flip):
                if f:
                    p[:3, 1:3] *= -1
        return out

    def truth(t):
        raw = []
        for p, r in hands(case, t):
            m = np.eye(4)
            m[:3, 3], m[:3, :3] = p, r.as_matrix()
            raw.append(m)
        pair = wrists(stream.operator.targets(*raw))
        if mode == "absolute":
            return pair
        return [state._relative_target(p, state._sides[s]["xr_anchor"], state._sides[s]["robot_anchor"])
                for s, p in zip(SIDES, pair)]

    position, rotation, rejected, seq, pending, peak = [], [], 0, 0, {}, 0.
    measured, previous = sim.q, None
    next_sample = next_tick = 0.
    for i in range(round(END * 1000)):
        t = i / 1000
        if i % 12 == 0:
            measured = sim.q
        if t >= next_sample:
            seq += 1
            s = sample(case, t, seq, base, rng)
            stream.accept(s, s.sample_ns, IdentityClock)
            next_sample += 1 / 72
        if t >= next_tick:
            next_tick += 1 / 60
            frame = stream.read(base + t)
            grip = frame.motion_ready and frame.controller.left_squeeze > .2
            pair = wrists((frame.left_wrist_pose, frame.right_wrist_pose)) if grip else (None, None)
            left, right, changed = state.update(*pair, *ik.forward_kinematics(measured), grip, grip,
                                                frame.motion_ready, now=t)
            if grip and not any(changed.values()):
                goal, _ = ik.solve_ik(left, right, measured)
                rejected += not ik.diagnostics.accepted
                goal = limit.apply(goal, measured, [state.approaching(s) for s in SIDES], 1 / 60)
                pending[i + int(rng.integers(2, 7))] = goal
            elif t > GRIP + .1:
                raise RuntimeError(f"Tracking stopped at {t:.2f} s: {frame.note} {state.message}")
        if i in pending:
            sim.command(pending.pop(i))
        sim.step()
        if t >= START and i % 10 == 0:
            actual, goal = ik.forward_kinematics(sim.q), truth(t)
            position.append([np.linalg.norm(a[:3, 3] - g[:3, 3]) * 1e3 for a, g in zip(actual, goal)])
            rotation.append([np.degrees(Rotation.from_matrix(a[:3, :3].T @ g[:3, :3]).magnitude())
                             for a, g in zip(actual, goal)])
            peak = max(peak, float(np.abs(sim.tau).max()))
    rows = []
    for k, side in enumerate(SIDES):
        p, r = np.array(position)[:, k], np.array(rotation)[:, k]
        rows.append(dict(model=model, side=side, tool="Dex1-1" if flip[k] else "none", mode=mode,
                         case=case, rot_weight=weight, pos_rms_mm=np.sqrt(np.mean(p**2)),
                         pos_p95_mm=np.percentile(p, 95), pos_max_mm=p.max(),
                         rot_rms_deg=np.sqrt(np.mean(r**2)), rot_max_deg=r.max(),
                         peak_Nm=peak, rejected=rejected))
    return [{k: round(float(v), 2) if isinstance(v, (float, np.floating)) else v for k, v in row.items()}
            for row in rows]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", nargs="+", choices=CONFIGS)
    parser.add_argument("--mode", nargs="+", choices=list(ROTATION_WEIGHT), default=list(ROTATION_WEIGHT))
    parser.add_argument("--case", nargs="+", choices=CASES, default=CASES)
    parser.add_argument("--rotation-weight", type=float, help="Override the per-mode IK weight")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    writer = None
    for model in args.models:
        for mode in args.mode:
            for case in args.case:
                for row in trial(model, mode, case, args.seed, args.rotation_weight):
                    if writer is None:
                        writer = csv.DictWriter(sys.stdout, fieldnames=row, lineterminator="\n")
                        writer.writeheader()
                    writer.writerow(row)
                sys.stdout.flush()


if __name__ == "__main__":
    main()
