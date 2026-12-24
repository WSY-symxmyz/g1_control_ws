"""Evaluate one quest_robot.sh run, simulated or real, with the same method.

Usage: quest_robot_eval.py RUN_FOLDER [OTHER_RUN_FOLDER]   (run inside the XR environment)
Writes evaluation.json. With two folders it also prints them side by side.
"""
import csv
import json
from pathlib import Path
import sys

import numpy as np

from g1_changer_description import COMMAND_NAMES
from g1_changer_description.arms import Gravity
from g1_xr_teleop.clearance import Clearance
from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK

SIDES = ("left", "right")
SHORT = ("shoulder pitch", "shoulder roll", "shoulder yaw", "elbow", "wrist roll")


def load(folder):
    with open(folder / "session.jsonl") as f:
        head = json.loads(next(f))
        rows = [json.loads(x) for x in f if x.startswith('{"tick"') and x.endswith("}\n")]
    with open(folder / "robot.csv") as f:
        table = list(csv.DictReader(f))
    table = [r for r in table if None not in r.values()]

    def column(key):
        return np.array([[float(r[f"{n}.{key}"] or "nan") for n in COMMAND_NAMES] for r in table])
    robot = dict(t=np.array([float(r["stamp"]) for r in table]),
                 weight=np.array([float(r["weight"] or 0) for r in table]),
                 **{k: column(k) for k in ("q", "dq", "tau", "temp", "cmd_q", "cmd_tau")})
    return head, rows, robot


def fit(tau, gravity, dq):
    """tau = scale * gravity + friction * sign(dq) + offset, robust least squares."""
    A = np.stack([gravity, np.tanh(dq / .03), np.ones_like(dq)], 1)
    use = np.ones(len(tau), bool)
    for _ in range(6):
        x, *_ = np.linalg.lstsq(A[use], tau[use], rcond=None)
        error = np.abs(tau - A @ x)
        use = error < max(3 * np.median(error), .05)
    return x


def evaluate(folder):
    head, rows, r = load(folder)
    model = head["model"]
    ik, gravity, clearance = NativeOptimizationIK("G1ARM5", urdf_model=model), Gravity(model), Clearance(model)
    t0 = rows[0]["tick"]
    tick = np.array([x["tick"] for x in rows])
    q = np.stack([np.interp(tick, r["t"], c) for c in r["q"].T], 1)
    width = 11
    kernel = np.ones(width) / width
    speed = np.stack([np.convolve(c, kernel, "same") for c in r["dq"].T], 1)
    dq = np.stack([np.interp(tick, r["t"], c) for c in speed.T], 1)
    load_now = np.array([gravity.compute(x) for x in r["q"][::5]])
    model_tau = np.stack([np.interp(r["t"], r["t"][::5], c) for c in load_now.T], 1)
    out = dict(model=model, simulated=folder.joinpath("fake").exists(), seconds=round(float(tick[-1] - t0), 1))

    active = np.array([[x["targets"][s] is not None for s in (0, 1)] for x in rows])
    out["stops"] = sorted({y for x in rows for y in x["reasons"] if "squeeze" not in y and "motion data" not in y
                           and "stale" not in y and "waiting" not in y and "Hold left X" not in y})
    for s, side in enumerate(SIDES):
        ids = np.flatnonzero(active[:, s])
        if len(ids) < 60:
            continue
        part = slice(5 * s, 5 * s + 5)
        goal = np.full((len(rows), 3), np.nan)
        turn = np.full(len(rows), np.nan)
        now = np.array([ik.forward_kinematics(x)[s] for x in q])
        for i in ids:
            g = np.array(rows[i]["targets"][s])
            goal[i] = g[:3, 3]
            turn[i] = np.degrees(np.arccos(np.clip((np.trace(g[:3, :3].T @ now[i, :3, :3]) - 1) / 2, -1, 1)))
        error = (now[:, :3, 3] - goal) * 1e3
        size = np.linalg.norm(error, axis=1)
        hand = np.full(len(rows), np.nan)
        hand[4:-4] = np.linalg.norm(goal[8:] - goal[:-8], axis=1) / np.maximum(tick[8:] - tick[:-8], 1e-3)
        # Holds: the target and the arm have been still for 1.2 s.
        n, holds, last = 72, [], -9.
        for i in range(n, len(rows)):
            w = goal[i - n:i + 1]
            if np.isnan(w).any() or tick[i] - last < 1.5 or np.ptp(w, axis=0).max() > .010 \
                    or np.abs(dq[i - n // 2:i + 1, part]).max() > .05:
                continue
            last = tick[i]
            m = (r["t"] > tick[i] - .6) & (r["t"] <= tick[i])
            holds.append(dict(t=round(float(tick[i] - t0), 1), tcp=goal[i].round(3).tolist(),
                              error_mm=round(float(np.mean(size[i - 36:i + 1])), 1),
                              up_mm=round(float(np.mean(error[i - 36:i + 1, 2])), 1),
                              rot_deg=round(float(np.mean(turn[i - 36:i + 1])), 1),
                              torque=r["tau"][m][:, part].mean(0).round(2).tolist(),
                              model=model_tau[m][:, part].mean(0).round(2).tolist()))
        result = dict(engaged_s=round(len(ids) / 60, 1), holds=len(holds), hold_list=holds)
        if holds:
            e = np.array([h["error_mm"] for h in holds])
            d = np.array([np.subtract(h["torque"], h["model"]) for h in holds])
            result.update(hold_median_mm=round(float(np.median(e)), 1), hold_worst_mm=round(float(e.max()), 1),
                          hold_up_mm=round(float(np.mean([h["up_mm"] for h in holds])), 1),
                          hold_torque_gap_Nm=np.abs(d).max(0).round(2).tolist())
        # Leave out the slow approach after each grip.
        begin = ids[np.r_[True, np.diff(ids) > 1]]
        since = np.full(len(rows), np.inf)
        for b in begin:
            since[b:] = tick[b:] - tick[b]
        bins = {}
        for low, high in ((.02, .1), (.1, .2), (.2, .4), (.4, 2.)):
            m = (hand >= low) & (hand < high) & ~np.isnan(size) & (since > 7)
            if m.sum() > 60:
                bins[f"{low}-{high}"] = [int(m.sum()), round(float(np.sqrt(np.mean(size[m]**2))), 1)]
        result["moving_rms_mm"] = bins
        # Joint friction and load from slow motion while this arm is under control.
        engaged = np.interp(r["t"], tick, active[:, s].astype(float)) > .99
        joints = {}
        for k in range(5):
            j = 5 * s + k
            m = engaged & (r["weight"] > .99) & (np.abs(speed[:, j]) > .04) & (np.abs(speed[:, j]) < .7)
            m &= np.abs(np.gradient(speed[:, j], r["t"])) < 3
            up, down = m & (speed[:, j] > 0), m & (speed[:, j] < 0)
            if min(up.sum(), down.sum()) < 60:
                continue
            g = model_tau[m, j]
            x = fit(r["tau"][m, j], g, speed[m, j])
            entry = dict(friction_Nm=round(float(x[1]), 2), samples=int(m.sum()))
            if np.ptp(np.percentile(g, [5, 95])) > .8:
                entry.update(load_scale=round(float(x[0]), 3), offset_Nm=round(float(x[2]), 2))
            joints[SHORT[k]] = entry
        result["joints"] = joints
        result["max_speed_rps"] = np.abs(speed[engaged][:, part]).max(0).round(2).tolist()
        result["max_torque_Nm"] = np.abs(r["tau"][engaged][:, part]).max(0).round(1).tolist()
        out[side] = result
    controlled = r["weight"] > .5
    if controlled.any():
        gaps = np.array([clearance(x)[0] for x in r["q"][controlled][::4]]) * 1e3
        out["closest_mm"] = gaps.min(0).round(1).tolist()
        out["hottest_C"] = float(np.nanmax(r["temp"]))
    work = [x["compute_ms"] for x in rows if x["command"]]
    if work:
        out["compute_ms_p99"] = round(float(np.percentile(work, 99)), 1)
    link = [x["link"].get("lost") for x in rows if x["link"].get("lost") is not None]
    out["lost_packets"] = int(link[-1]) if link else None
    (folder / "evaluation.json").write_text(json.dumps(out, indent=1) + "\n")
    return out


def show(out):
    print(f"model {out['model']}, {out['seconds']} s, lost packets {out['lost_packets']}, "
          f"closest left/right {out.get('closest_mm')} mm, hottest {out.get('hottest_C')} C, "
          f"compute p99 {out.get('compute_ms_p99')} ms")
    print("stops:", out["stops"] or "none")
    for side in SIDES:
        x = out.get(side)
        if not x:
            continue
        print(f"\n{side.upper()} engaged {x['engaged_s']} s, {x['holds']} holds, median {x.get('hold_median_mm')} mm, "
              f"worst {x.get('hold_worst_mm')} mm, mean vertical {x.get('hold_up_mm')} mm")
        for h in x["hold_list"]:
            print(f"  {h['t']:6.1f} s at {h['tcp']} error {h['error_mm']} mm (up {h['up_mm']}), rot {h['rot_deg']} deg, "
                  f"torque-model {np.subtract(h['torque'], h['model']).round(2).tolist()}")
        print("  moving RMS by hand speed (m/s: samples, mm):", x["moving_rms_mm"])
        print("  largest hold torque gap:", x.get("hold_torque_gap_Nm"), "max torque", x["max_torque_Nm"],
              "max speed", x["max_speed_rps"])
        for name, j in x["joints"].items():
            print(f"  {name:15} {j}")


if __name__ == "__main__":
    results = [evaluate(Path(p)) for p in sys.argv[1:]]
    for path, result in zip(sys.argv[1:], results):
        print("\n=====", path)
        show(result)
