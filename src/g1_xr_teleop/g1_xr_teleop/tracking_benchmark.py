"""Offline tracking benchmark. No ROS publishers, viewer or hardware dependencies."""
import argparse
import csv
import sys

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from g1_changer_description import CONFIGS
from g1_mujoco_sim.core import ArmSimulation, TRACKING
from .native_optimization_ik import NativeOptimizationIK

AMPLITUDE = np.array([-.45, .25, .20, .35, .28, -.45, -.25, -.20, .35, .28])
CASES = ("continuous", "joint60", "pose60", "quest")


def path(ms):
    return AMPLITUDE * np.sin(np.pi * ms / 2000)**2


def rms(x):
    return np.sqrt(np.mean(np.square(x)))


def events(case, seed):
    """Indexed by IK tick. Sampling and latency are synthetic, in ms."""
    rng = np.random.default_rng(seed)
    packets = {}
    for tick in range(240):
        at = round(tick * 1000 / 60)
        stamp = at
        delay = 0
        noise = np.zeros((2, 6))
        if case == "quest":
            if tick and rng.random() < .02:
                continue
            # Latest available 90 Hz controller frame at the 60 Hz IK tick.
            stamp = int(at * 90 / 1000) * 1000 / 90
            noise = rng.normal(size=(2, 6)) * ([.0005]*3 + [np.deg2rad(.1)]*3)
            delay = int(rng.integers(2, 7))
        packets[at] = stamp, noise, delay
    return packets


def trial(config, case, mode, seed):
    sim = ArmSimulation(config, tracking=mode)
    desired = mj.MjData(sim.model)
    use_ik = case in ("pose60", "quest")
    if use_ik:
        opts = {} if mode == "baseline" else dict(
            filter_weights=(1.,), regularization_weight=.001, smooth_weight=.01)
        ik = NativeOptimizationIK("G1ARM5", urdf_model=config, max_output_step_rad=.16, **opts)
    packets = events(case, seed)
    for _ in range(2000):
        sim.step()
    errors, distances, tracking, rotations, torque = [], [], [], [], []
    rejected = 0
    pending = {}
    for i in range(4000):
        if i % 12 == 0:
            measured = sim.q
        if case == "continuous":
            sim.command(path(i), period=0.)
        elif i in packets:
            stamp, noise, delay = packets[i]
            goal = path(stamp)
            if use_ik:
                poses = ik.forward_kinematics(goal)
                for pose, n in zip(poses, noise):
                    pose[:3, 3] += n[:3]
                    pose[:3, :3] = Rotation.from_rotvec(n[3:]).as_matrix() @ pose[:3, :3]
                goal, _ = ik.solve_ik(*poses, measured)
                rejected += int(not ik.diagnostics.accepted)
            pending[i + delay] = goal
        if i in pending:
            sim.command(pending.pop(i))
        sim.step()
        torque.append(sim.tau)
        if i % 10 != 9:
            continue
        sim.forward()
        errors.append(sim.q - path(i))
        for goal, result in ((path(i), distances), (sim.target, tracking)):
            desired.qpos[sim.qid] = goal
            mj.mj_kinematics(sim.model, desired)
            result.extend(np.linalg.norm((sim.data.xpos - desired.xpos)[sim.tcp], axis=1)*1000)
            if result is distances:
                dots = np.abs(np.sum(sim.data.xquat[sim.tcp]*desired.xquat[sim.tcp], axis=1))
                rotations.extend(np.degrees(2*np.arccos(np.clip(dots, 0., 1.))))
    metrics = dict(joint_deg=np.degrees(rms(errors)), raw_mm=rms(distances),
                   p95_mm=np.percentile(distances, 95), peak_mm=max(distances),
                   ref_mm=rms(tracking), rotation_deg=rms(rotations),
                   peak_Nm=np.max(np.abs(torque)))
    if not np.isfinite(list(metrics.values())).all() or sim.data.time < 5.999:
        raise RuntimeError("Divergent simulation")
    return dict(model=config, case=case, mode=mode, seed=seed,
                **{k: round(float(v), 4) for k, v in metrics.items()}, rejected=rejected)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", choices=CONFIGS)
    parser.add_argument("--case", choices=CASES, nargs="+", default=CASES)
    parser.add_argument("--mode", choices=TRACKING, nargs="+", default=TRACKING)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    writer = None
    for case in args.case:
        for mode in args.mode:
            row = trial(args.model, case, mode, args.seed)
            if writer is None:
                writer = csv.DictWriter(sys.stdout, fieldnames=row, lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)
            sys.stdout.flush()


if __name__ == "__main__":
    main()
