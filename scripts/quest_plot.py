"""Run with /usr/bin/python3 -I and the samples.csv path."""
import csv
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

path = Path(sys.argv[1])
with path.open() as f:
    records = list(csv.DictReader(f))
if not records:
    raise SystemExit("No arm was moved in this run. Nothing to plot")
start = min(float(row["t_s"]) for row in records)
fig, ax = plt.subplots(3, 1, figsize=(13, 7), sharex=True, constrained_layout=True)
for line, side in enumerate(("left", "right")):
    rows = [row for row in records if row["side"] == side]
    if not rows:
        continue
    def data(key):
        return np.array([float(row[key]) for row in rows])
    t = data("t_s") - start
    breaks = np.where(np.diff(t) > .08)[0]+1
    def split(y):
        return np.insert(y, breaks, np.nan)
    for key, color in [("goal", "#778397"), ("actual", "#007970" if line==0 else "#b35616")]:
        ax[line].plot(split(t), split(data(key+"_z_m")*1000), lw=1.7 if key=="goal" else 1.1,
                      label="XR target" if key=="goal" else "Measured",color=color)
    ax[line].set_ylabel(side.capitalize()+" TCP z (mm)")
    ax[-1].plot(split(t), split(data("error_mm")), lw=1., label=side.capitalize(), color=color)
ax[-1].axhline(3,ls="--",lw=.9,color="#59687d",label="3 mm")
ax[-1].set_ylabel("3D error (mm)")
ax[-1].set_xlabel("Seconds from first active sample")
for a in ax:
    a.grid(alpha=.18)
    a.legend(loc="upper left",ncol=3,framealpha=.8)
    a.spines[["top","right"]].set_visible(False)
info = {}
session = path.with_name("session.jsonl")
if session.is_file():
    with session.open() as f:
        info = json.loads(f.readline())
title = ["Quest to MuJoCo" if info.get("simulation", True) else "Quest to REAL G1", "G1 " + info.get("model", "model unknown"), info.get("backend"), info.get("mode")]
fig.suptitle("   /   ".join(x for x in title if x),fontsize=16)
fig.savefig(path.with_name("tracking.png"),dpi=145)
