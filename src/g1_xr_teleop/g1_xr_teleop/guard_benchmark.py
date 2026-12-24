"""Random hostile hand targets against the contact guard. Offline, no ROS.

Hands cross the chest, each other, the flanks and the hips. Reports the smallest
physical clearance and the error after returning to a free pose.
"""
import argparse

import numpy as np

from g1_changer_description import CONFIGS
from g1_changer_description.arms import Gravity
from g1_mujoco_sim.core import ArmSimulation
from g1_mujoco_sim.twin import ArmPlant, REST, ServoLaw
from .clearance import Clearance, ClearanceGuard
from .native_optimization_ik import NativeOptimizationIK


def trial(model, plant, seconds=60, seed=0, limit=.005, abduction=.06, speed=1.5, payload=1.25, guard_on=True, brake=None,
          high=(.4, .4, .45),
          low=(-.1, -.25, -.35)):
    rng = np.random.default_rng(seed)
    ik = NativeOptimizationIK("G1ARM5", urdf_model=model, max_output_step_rad=.1, filter_weights=(1.,),
                              regularization_weight=.001, smooth_weight=.01, rotation_weight=.1,
                              min_abduction_rad=abduction if guard_on else None, restart_after=30)
    brake = brake or (.12 if plant == "sim" else .25)
    guard, check, gravity = ClearanceGuard(model, limit, brake=brake), Clearance(model), Gravity(model)
    if plant == "sim":
        arm = ArmSimulation(model)
        arm.data.qpos[arm.qid] = REST
        arm.hold()
        arm.forward()
    else:
        arm = ArmPlant(model, payload, .8)
        law = ServoLaw(REST, speed, velocity_feedforward=True)
    free = [p.copy() for p in ik.forward_kinematics(np.r_[0, .15, 0, 0, 0, 0, -.15, 0, 0, 0])]
    goal, tip = [p.copy() for p in free], [p[:3, 3].copy() for p in ik.forward_kinematics(REST)]
    last, measured = REST.copy(), REST.copy()
    closest, pair, active, ticks, recovery = 1., "", 0, 0, []
    pending = {}
    for i in range(seconds * 1000):
        phase = (i // 1000) % 7
        if i % 1000 == 0:
            for s, sign in enumerate((1, -1)):
                goal[s] = free[s].copy()
                if phase < 4:
                    # Uniform over a box that includes the torso, legs and the far side.
                    goal[s][:3, 3] = rng.uniform(low, high) * [1, sign, 1]
        if i % 20 == 0:
            measured = np.array(arm.q)
        if i % 17 == 0:
            target = []
            for s in (0, 1):
                tip[s] += np.clip(goal[s][:3, 3] - tip[s], -.012, .012)   # Up to 0.7 m/s per axis
                pose = goal[s].copy()
                pose[:3, 3] = tip[s]
                target.append(pose)
            start = np.clip(last, measured - .09, measured + .09)
            q, _ = ik.solve_ik(*target, start)
            if guard_on:
                q = np.array(guard.apply(q, start, (True, True), measured))
                active += any(guard.active)
            last = q
            ticks += 1
            pending[i + 5] = q
        q = pending.pop(i, None)
        if plant == "sim":
            if q is not None:
                arm.command(q)
            arm.step()
        else:
            if q is not None:
                law.stream(q, np.array(arm.q), gravity.compute(measured), i * 1e-3)
            if i % 20 == 0:
                command = law.tick(i * 1e-3)
            arm.step(*command)
        if i % 10 == 0:
            d, names = check(arm.q)
            if min(d) < closest:
                closest, pair = min(d), names[int(np.argmin(d))]
        if i % 7000 == 6999:
            now = ik.forward_kinematics(arm.q)
            recovery.append(max(np.linalg.norm(a[:3, 3] - f[:3, 3]) for a, f in zip(now, free)) * 1e3)
    return dict(model=model, plant=plant, seed=seed, closest_mm=round(closest * 1e3, 1), pair=pair,
                guard_active=round(active / ticks, 2), recovery_mm=round(float(max(recovery)), 1),
                stuck=int(sum(r > 40 for r in recovery)), rounds=len(recovery))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("models", nargs="+", choices=CONFIGS)
    parser.add_argument("--plant", choices=["sim", "robot"], nargs="+", default=["sim", "robot"])
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--brake", type=float)
    parser.add_argument("--no-guard", action="store_true")
    args = parser.parse_args()
    for model in args.models:
        for plant in args.plant:
            print(trial(model, plant, args.seconds, args.seed, guard_on=not args.no_guard, brake=args.brake), flush=True)


if __name__ == "__main__":
    main()
