"""Counterfactual offline replay of the last right-only segment, fixed timing."""
from pathlib import Path
import json
import sys
import numpy as np
from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK
from g1_mujoco_sim.core import ArmSimulation
from quest_report import lag, rms

path = Path(sys.argv[1])
rows = [json.loads(line) for line in path.open()]
segment = []
for row in rows[::-1]:
    if "tick" not in row:
        continue
    if row["targets"][1] and not row["targets"][0]:
        segment.append(row)
    elif segment:
        break
segment.reverse()
t = np.array([r["tick"] for r in segment])
first = t[0]
t -= first
q0 = np.array(next(r["q"] for r in rows[::-1] if "state" in r and r["state"] <= first))
target = np.array([r["targets"][1] for r in segment])
for mode in ("baseline", "velocity"):
    config = rows[0]["model"]
    sim = ArmSimulation(config, tracking=mode)
    sim.data.qpos[sim.qid] = q0
    sim.hold()
    sim.forward()
    opts = {} if mode == "baseline" else dict(
        filter_weights=(1.,), regularization_weight=.001, smooth_weight=.01)
    ik = NativeOptimizationIK("G1ARM5", urdf_model=config, max_output_step_rad=.16, **opts)
    measured = sim.q
    actual = []
    k = 0
    pending = {}
    for i in range(round(t[-1]*1000)+1):
        if i % 12 == 0:
            measured = sim.q
        while k < len(t) and round(t[k]*1000) == i:
            sim.forward()
            actual.append(sim.data.xpos[sim.tcp[1]].copy())
            if k:
                left = ik.forward_kinematics(measured)[0]
                goal, _ = ik.solve_ik(left, target[k], measured)
                goal[:5] = q0[:5]
                pending[i+round(segment[k]["compute_ms"])] = goal
            k += 1
        if i in pending:
            sim.command(pending.pop(i))
        sim.step()
    a = np.array(actual)
    p = target[:,:3,3]
    e = np.linalg.norm(a-p,axis=1)*1000
    print(mode,len(t),"RMS_mm",rms(e),"p95_mm",np.percentile(e,95),"lag_ms",lag(t,p,a),flush=True)
