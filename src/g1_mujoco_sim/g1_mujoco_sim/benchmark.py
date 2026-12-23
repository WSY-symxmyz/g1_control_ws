"""Deterministic free-space comparison. No ROS node or hardware transport."""
import argparse
import time

import mujoco as mj
import numpy as np

from g1_changer_description import CONFIGS
from .core import ArmSimulation


def trial(config, reference, scale):
    sim = ArmSimulation(config, reference, scale, tracking="baseline")
    desired = mj.MjData(sim.model)
    initial = sim.data.xpos[sim.tcp].copy()
    errors, distances, torques, response = [], [], [], []
    start = time.perf_counter()
    for i in range(8000):
        if i == 2000:
            sim.forward()
            sag = np.linalg.norm(sim.data.xpos[sim.tcp] - initial, axis=1).max()
        if 2000 <= i < 6000:
            t = (i - 2000) * .001
            sim.goal = np.tile([-.45, .25, .20, .35, .28], 2) * np.sin(np.pi*t/2)**2
            sim.goal[[6, 7]] *= -1
        if i == 6000:
            sim.goal = np.zeros(10)
            sim.goal[[0, 5]] = -.3
        sim.step()
        torques.append(sim.tau)
        if 2000 <= i < 6000 and i % 10 == 9:
            sim.forward()
            desired.qpos[sim.qid] = sim.goal
            mj.mj_kinematics(sim.model, desired)
            errors.append(sim.q - sim.goal)
            distances.extend(np.linalg.norm((sim.data.xpos - desired.xpos)[sim.tcp], axis=1))
        if i >= 6000:
            response.append(-sim.q[0])
    elapsed = time.perf_counter() - start
    t90 = np.flatnonzero(np.array(response) >= .27)
    def rms(values):
        return np.sqrt(np.mean(np.square(values)))
    result = [sag*1000, np.degrees(rms(errors)), rms(distances)*1000, rms(torques),
              np.max(np.abs(torques)), t90[0]+1 if t90.size else -1,
              max(0., max(response)-.3)*100/.3, 8/elapsed]
    print(config, reference if scale else "off", *(f"{x:.4f}" for x in result), flush=True)
    if not np.isfinite(result).all() or (scale and not t90.size) or (scale and sag > .001) or rms(errors) > .1:
        raise RuntimeError("Arm regression failed")
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", choices=CONFIGS)
    args = parser.parse_args()
    print("model mode drift_mm joint_rms_deg tcp_rms_mm tau_rms_Nm peak_Nm t90_ms overshoot_pct RTF")
    for ref, scale in [("actual", 0.), ("target", 1.), ("actual", 1.)]:
        trial(args.model, ref, scale)


if __name__ == "__main__":
    main()
