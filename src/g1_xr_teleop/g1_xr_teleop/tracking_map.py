"""Tracking error over workspace, hand speed and uncertain robot parameters. Offline.

Uses the hardware twin with the real IK, contact guard and servo law.
  tracking_map.py workspace|speed|sensitivity --model left --out DIR
"""
import argparse
import csv
from itertools import product
from multiprocessing import Pool
import os
from pathlib import Path

import numpy as np

from g1_changer_description import CONFIGS
from g1_changer_description.arms import Gravity
from g1_mujoco_sim.twin import REST, ArmPlant, ServoLaw
from .clearance import ClearanceGuard
from .native_optimization_ik import NativeOptimizationIK
from .workspace import LOWER, UPPER

START = np.array([-.0, .15, 0., 0., 0., 0., -.15, 0., 0., 0.])
SPEEDS = (.05, .1, .2, .3, .5, .7, 1.)
TIERS = (.5, 1., 1.5)
AXES = dict(forward=0, lateral=1, vertical=2)
_cache = {}


def tools(model):
    if model not in _cache:
        ik = NativeOptimizationIK("G1ARM5", urdf_model=model, max_output_step_rad=.1, filter_weights=(1.,),
                                  regularization_weight=.001, smooth_weight=.01, rotation_weight=.1,
                                  min_abduction_rad=.06, restart_after=30)
        _cache[model] = ik, ClearanceGuard(model, .005), Gravity(model)
    return _cache[model]


def run(model, path, seconds, speed=1., payload=1.25, friction=.8, feedback_ms=20, delay_ms=5,
        seed=0, start=START, sample=10):
    """path(t) gives both 4x4 targets. Returns times, errors in mm and degrees, and extras."""
    rng = np.random.default_rng(seed)
    ik, guard, gravity = tools(model)
    ik.reset(start)
    guard.reset()
    arm = ArmPlant(model, payload, friction, start)
    law = ServoLaw(start, speed, velocity_feedforward=True)
    history, last, pending = [np.array(start)], np.array(start), {}
    rows, limited, peak, gap = [], 0, 0., 1.
    tick = newest = 0
    target = path(0.)
    command = law.tick(0.)
    for i in range(round(seconds * 1000)):
        t = i / 1000
        if i % 20 == 0:
            history.append(np.array(arm.q))
        if t >= newest / 72:
            newest += 1
            target = [p.copy() for p in path(t)]
            for p in target:
                p[:3, 3] += rng.normal(size=3) * .0005
        if t >= tick / 60:
            tick += 1
            # Feedback arrives in 20 ms steps after the assumed latency.
            measured = history[max(0, len(history) - 1 - round((feedback_ms - 20) / 20))]
            base = np.clip(last, measured - .09, measured + .09)
            q, _ = ik.solve_ik(*target, base)
            q = np.array(guard.apply(q, base, (True, True), measured))
            limited += any(guard.active)
            gap = min(gap, *guard.values)
            last = q
            pending[i + delay_ms] = q, measured
        if i in pending:
            q, measured = pending.pop(i)
            law.stream(q, np.array(arm.q), gravity.compute(measured), t)
        if i % 20 == 0:
            command = law.tick(t)
        arm.step(*command)
        peak = max(peak, float(np.abs(arm.tau).max()))
        if i % sample == 0:
            row = [t]
            for goal, now in zip(path(t), ik.forward_kinematics(arm.q)):
                turn = (np.trace(goal[:3, :3].T @ now[:3, :3]) - 1) / 2
                row += [np.linalg.norm(goal[:3, 3] - now[:3, 3]) * 1e3, np.degrees(np.arccos(np.clip(turn, -1, 1))),
                        *now[:3, 3]]
            rows.append(row)
    return np.array(rows), dict(limited=limited / tick, peak_Nm=peak, gap_mm=gap * 1e3)


def neutral(model):
    return [p.copy() for p in tools(model)[0].forward_kinematics(np.zeros(10))]


def smooth(u):
    u = np.clip(u, 0., 1.)
    return u * u * (3 - 2 * u)


def workspace_job(job):
    model, offset, payload, friction = job
    base = neutral(model)
    goal = [p.copy() for p in base]
    for p, sign in zip(goal, (1., -1.)):
        p[:3, 3] += np.array(offset) * [1., sign, 1.]
    first = [p.copy() for p in tools(model)[0].forward_kinematics(START)]
    travel = max(np.linalg.norm(g[:3, 3] - f[:3, 3]) for g, f in zip(goal, first))
    move = max(1., travel / .15 * 1.5)

    def path(t):
        out = []
        for f, g in zip(first, goal):
            p = g.copy()
            p[:3, 3] = f[:3, 3] + smooth(t / move) * (g[:3, 3] - f[:3, 3])
            out.append(p)
        return out
    rows, info = run(model, path, move + 2.5, payload=payload, friction=friction)
    settled = rows[rows[:, 0] > move + 1.8]
    # Solve without load, limits or guard: the best this arm can do there.
    ik = tools(model)[0]
    q = START.copy()
    for _ in range(60):
        q, _ = ik.solve_ik(*goal, q)
    best = ik.forward_kinematics(q)
    result = []
    for k, side in enumerate(("left", "right")):
        turn = (np.trace(goal[k][:3, :3].T @ best[k][:3, :3]) - 1) / 2
        x, y, z = goal[k][:3, 3] * [1., (1, -1)[k], 1.]
        result.append(dict(
            model=model, side=side, x=x, y_out=y, z=z, in_box=bool(np.all([x, y, z] >= LOWER - 1e-9)
                                                                   and np.all([x, y, z] <= UPPER + 1e-9)),
            pos_mm=settled[:, 1 + 5 * k].mean(), rot_deg=settled[:, 2 + 5 * k].mean(),
            ideal_mm=np.linalg.norm(goal[k][:3, 3] - best[k][:3, 3]) * 1e3,
            ideal_deg=np.degrees(np.arccos(np.clip(turn, -1, 1))), **info))
    return result


def speed_job(job):
    model, axis, speed, tier, payload, friction = job
    base = neutral(model)
    for p, sign in zip(base, (1., -1.)):
        p[:3, 3] += np.array([.02, .05 * sign, .05])
    amplitude = .05                                   # 10 cm stroke, as in the live tests
    omega = speed / amplitude
    cycles = max(3, int(np.ceil(4 * omega / (2 * np.pi))))
    lead = 2.5
    seconds = lead + cycles * 2 * np.pi / omega

    def path(t):
        out = []
        for p, sign in zip(base, (1., -1.)):
            g = p.copy()
            s = amplitude * np.sin(omega * (t - lead)) if t > lead else 0.
            g[AXES[axis], 3] += s * (sign if axis == "lateral" else 1.)
            out.append(g)
        return out
    rows, info = run(model, path, seconds, tier, payload, friction)
    use = rows[rows[:, 0] > lead + 2 * np.pi / omega]
    result = []
    for k, side in enumerate(("left", "right")):
        e = use[:, 1 + 5 * k]
        track = use[:, 3 + 5 * k + AXES[axis]]
        # First harmonic of the measured motion gives gain and delay.
        phase = omega * (use[:, 0] - lead)
        a, b = 2 * np.mean((track - track.mean()) * np.sin(phase)), 2 * np.mean((track - track.mean()) * np.cos(phase))
        if axis == "lateral" and k:
            a, b = -a, -b
        result.append(dict(model=model, side=side, axis=axis, hand_mps=speed, tier=tier, payload=payload,
                           friction=friction, rms_mm=np.sqrt(np.mean(e**2)), p95_mm=np.percentile(e, 95),
                           rot_rms_deg=np.sqrt(np.mean(use[:, 2 + 5 * k]**2)),
                           gain=np.hypot(a, b) / amplitude, delay_ms=np.arctan2(-b, a) / omega * 1e3, **info))
    return result


def sensitivity_job(job):
    model, seed = job
    rng = np.random.default_rng(1000 + seed)
    p = dict(payload=rng.uniform(.9, 1.6), friction=rng.uniform(.2, 1.5), feedback_ms=int(rng.choice([20, 40, 60, 80])),
             delay_ms=int(rng.integers(2, 21)), tier=float(rng.choice(TIERS)))
    base = neutral(model)
    # Slow point-to-point motion through the area used in the live runs, then holds.
    points = [np.array([.02, .05, .05]) + rng.uniform([-.08, -.05, -.12], [.06, .12, .2]) for _ in range(5)]
    points.insert(0, np.array([.02, .05, .05]))
    move, hold = 1.6, 1.4

    def path(t):
        i = min(int(t / (move + hold)), len(points) - 2)
        u = smooth((t - i * (move + hold)) / move)
        d = points[i] + u * (points[i + 1] - points[i])
        out = []
        for g, sign in zip(base, (1., -1.)):
            g = g.copy()
            g[:3, 3] += d * [1., sign, 1.]
            out.append(g)
        return out
    seconds = (move + hold) * (len(points) - 1)
    tier = p.pop("tier")
    rows, info = run(model, path, seconds, tier, seed=seed, **p)
    since = rows[:, 0] % (move + hold)
    result = []
    for k, side in enumerate(("left", "right")):
        still, moving = rows[since > move + .8], rows[(since < move) & (rows[:, 0] > move)]
        result.append(dict(model=model, side=side, seed=seed, tier=tier, **p,
                           hold_mm=np.sqrt(np.mean(still[:, 1 + 5 * k]**2)),
                           moving_mm=np.sqrt(np.mean(moving[:, 1 + 5 * k]**2)), **info))
    return result


def jobs(kind, model, quick):
    if kind == "workspace":
        step = .10 if quick else .07
        grid = product(np.arange(-.21, .22, step), np.arange(-.14, .24, step), np.arange(-.35, .43, step))
        return workspace_job, [(model, tuple(np.round(o, 3)), 1.25, .8) for o in grid]
    if kind == "speed":
        speeds, axes = ((.1, .3, .7), ("vertical",)) if quick else (SPEEDS, tuple(AXES))
        plants = ((1.25, .8),) if quick else ((1.25, .8), (1., .3))
        return speed_job, [(model, a, v, r, *p) for a, v, r, p in product(axes, speeds, TIERS, plants)]
    return sensitivity_job, [(model, s) for s in range(40 if quick else 240)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=["workspace", "speed", "sensitivity"])
    parser.add_argument("--model", nargs="+", choices=CONFIGS, default=["left"])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--quick", action="store_true", help="coarser grid")
    parser.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    for model in args.model:
        function, work = jobs(args.kind, model, args.quick)
        path = args.out / f"{args.kind}_{model}.csv"
        with Pool(args.workers) as pool, open(path, "w", newline="") as f:
            writer = None
            for rows in pool.imap_unordered(function, work, chunksize=2):
                for row in rows:
                    row = {k: round(float(v), 4) if isinstance(v, (float, np.floating)) else v for k, v in row.items()}
                    if writer is None:
                        writer = csv.DictWriter(f, fieldnames=row, lineterminator="\n")
                        writer.writeheader()
                    writer.writerow(row)
        print(path, len(work), "trials", flush=True)


if __name__ == "__main__":
    main()
