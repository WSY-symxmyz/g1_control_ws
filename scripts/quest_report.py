"""Segment active squeezes and compare PC-side XR targets with simulator feedback."""
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation
from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK


def rms(x):
    return np.sqrt(np.mean(np.square(x)))


def lag(t, target, actual):
    # Use the same overlap for every candidate. Do not align primary errors.
    if t[-1]-t[0] < 1.5 or np.linalg.norm(np.ptp(target, axis=0)) < .025:
        return None
    inner = (t > t[0]+.25) & (t < t[-1]-.25)
    def loss(ms):
        ref = np.stack([np.interp(t[inner]-ms*.001, t, x) for x in target.T], axis=1)
        return rms(actual[inner]-ref)
    best = min(range(-100, 251, 2), key=loss)
    return best if -100 < best < 250 else None


def report(path):
    ticks, states = [], []
    with path.open() as f:
        model = json.loads(next(f))["model"]
        for line in f:
            if not line.endswith("\n"):
                break
            row = json.loads(line)
            if "tick" in row:
                ticks.append(row)
            elif row.get("q") is not None:
                states.append(row)
    if not ticks or len(states) < 2:
        print("No usable input or simulation feedback.")
        return
    ik = NativeOptimizationIK("G1ARM5", urdf_model=model)
    ts = np.array([r["state"] for r in states])
    if np.any(np.diff(ts) <= 0):
        raise ValueError("Non-monotone feedback timestamps")
    q = np.array([r["q"] for r in states])
    times = np.array([r["tick"] for r in ticks])
    idx = np.searchsorted(ts, times).clip(1, len(ts)-1)
    valid = (times >= ts[0]) & (times <= ts[-1]) & (ts[idx]-ts[idx-1] < .05)
    interpolated = np.stack([np.interp(times, ts, x) for x in q.T], axis=1)
    output = []
    samples = []
    for side, label in enumerate(("left", "right")):
        active = np.array([r["targets"][side] is not None for r in ticks])
        ids = np.flatnonzero(active & valid)
        groups = np.split(ids, np.where((np.diff(ids)>1) | (np.diff(times[ids])>.1))[0]+1)
        for group in groups:
            if len(group) < 3:
                continue
            t = times[group]
            rows = [ticks[i] for i in group]
            target = np.array([r["targets"][side] for r in rows])
            command = np.array([ik.forward_kinematics(r["command"])[side] for r in rows])
            measured = np.array([ik.forward_kinematics(interpolated[i])[side] for i in group])
            p, c, a = [x[:, :3, 3] for x in (target, command, measured)]
            e = 1000*np.linalg.norm(p-a, axis=1)
            rot = Rotation.from_matrix(target[:, :3, :3].transpose(0,2,1) @ measured[:, :3, :3])
            events = [r["events"] for r in rows]
            metrics = dict(start_s=t[0]-times[0], duration_s=t[-1]-t[0],
                           tick_hz=(len(t)-1)/(t[-1]-t[0]),
                           event_hz=(events[-1]-events[0])/(t[-1]-t[0]) if None not in events else 0.,
                           compute_p95_ms=np.percentile([r["compute_ms"] for r in rows],95),
                           x_mm=np.ptp(p[:,0])*1000, y_mm=np.ptp(p[:,1])*1000,
                           z_mm=np.ptp(p[:,2])*1000, tcp_rms_mm=rms(e),
                           p95_mm=np.percentile(e,95), peak_mm=max(e),
                           ik_rms_mm=rms(np.linalg.norm(p-c,axis=1))*1000,
                           servo_rms_mm=rms(np.linalg.norm(c-a,axis=1))*1000,
                           rotation_rms_deg=rms(np.degrees(rot.magnitude())))
            angle = np.degrees(rot.magnitude())
            for j, instant in enumerate(t):
                samples.append([label,instant-times[0],*p[j],*c[j],*a[j],e[j],
                                np.linalg.norm(p[j]-c[j])*1000,np.linalg.norm(c[j]-a[j])*1000,
                                angle[j], rows[j]["compute_ms"]])
            output.append(dict(side=label,n=len(group),lag_ms=lag(t,p,a),
                               **{k:round(float(v),3) for k,v in metrics.items()}))
    with path.with_name("samples.csv").open("w") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(["side","t_s"] + [f"{k}_{ax}_m" for k in ("goal","ik","actual") for ax in "xyz"]
                        + ["error_mm","ik_mm","servo_mm","rot_deg","compute_ms"])
        writer.writerows(samples)
    output.sort(key=lambda r:r["start_s"])
    if not output:
        print("No active segments. Controller events:",ticks[-1]["events"])
        return
    with path.with_name("segments.csv").open("w") as f:
        writer=csv.DictWriter(f,fieldnames=list(output[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(output)
    for r in output:
        print(f"{r['start_s']:7.2f}s {r['side']:5} {r['duration_s']:5.2f}s "
              f"RMS {r['tcp_rms_mm']:.2f} mm  P95 {r['p95_mm']:.2f} mm  "
              f"lag {r['lag_ms']} ms  IK {r['ik_rms_mm']:.2f} mm  "
              f"servo {r['servo_rms_mm']:.2f} mm")
    print(path.with_name("segments.csv"))


if __name__ == "__main__":
    report(Path(sys.argv[1]))
