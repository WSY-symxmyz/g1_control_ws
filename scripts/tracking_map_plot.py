"""Plot tracking_map CSV files. Run with /usr/bin/python3 -I and the folder."""
import csv
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Rectangle
import numpy as np

INK, SOFT, GRID = "#191919", "#666666", "#e4e4e4"
BLUE = LinearSegmentedColormap.from_list("b", ["#cce3fd", "#84b9f3", "#338ced", "#1b64be", "#0e3d7e"])
ORANGE = LinearSegmentedColormap.from_list("o", ["#fde3d3", "#f9b48d", "#f47230", "#b84a12", "#6d2905"])
SERIES = ("#257de0", "#f47230", "#00b894")
plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.labelcolor": SOFT, "xtick.color": SOFT,
                     "ytick.color": SOFT, "axes.edgecolor": GRID, "axes.titlecolor": INK})


def load(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def workspace(folder, model):
    rows = load(folder / f"workspace_{model}.csv")
    fig, axes = plt.subplots(2, 2, figsize=(11, 10), constrained_layout=True)
    for column, side in enumerate(("left", "right")):
        mine = [r for r in rows if r["side"] == side]
        ys = sorted({float(r["y_out"]) for r in mine})
        y = min(ys, key=lambda v: abs(v - .22))
        cut = [r for r in mine if float(r["y_out"]) == y]
        xs, zs = sorted({float(r["x"]) for r in cut}), sorted({float(r["z"]) for r in cut})
        for line, (key, cmap, top, name) in enumerate((("pos_mm", BLUE, 40, "Position error (mm)"),
                                                        ("rot_deg", ORANGE, 60, "Orientation error (deg)"))):
            ax = axes[line][column]
            image = np.full((len(zs), len(xs)), np.nan)
            for r in cut:
                i, j = zs.index(float(r["z"])), xs.index(float(r["x"]))
                far = float(r["ideal_mm"]) >= 10
                image[i, j] = np.nan if far else float(r[key])
                ax.text(j, i, "–" if far else f"{float(r[key]):.0f}", ha="center", va="center", fontsize=9,
                        color=SOFT if far else "white" if float(r[key]) > .5 * top else INK)
            shown = ax.imshow(image, origin="lower", cmap=cmap, vmin=0, vmax=top, aspect="auto")
            ax.set_xticks(range(len(xs)), [f"{v:.2f}" for v in xs])
            ax.set_yticks(range(len(zs)), [f"{v:.2f}" for v in zs])
            ax.set_xticks(np.arange(-.5, len(xs)), minor=True)
            ax.set_yticks(np.arange(-.5, len(zs)), minor=True)
            ax.grid(which="minor", color="white", lw=2)
            ax.tick_params(which="both", length=0)
            ax.spines[:].set_visible(False)
            inside_x = [j for j, v in enumerate(xs) if .10 <= v <= .42]
            inside_z = [i for i, v in enumerate(zs) if -.25 <= v <= .35]
            ax.add_patch(Rectangle((inside_x[0] - .5, inside_z[0] - .5), len(inside_x), len(inside_z), fill=False,
                                   ec=INK, lw=1.5, ls=(0, (6, 4)), zorder=5))
            tool = "Dex1-1" if (model in ("both", "dex1") or model == side) else "no gripper"
            ax.set_title(f"{side.capitalize()} arm, {tool}: {name.lower()}", loc="left", fontsize=11)
            ax.set_xlabel("Forward from pelvis (m)")
            ax.set_ylabel("Height from pelvis (m)")
            fig.colorbar(shown, ax=ax, shrink=.8, label=name).outline.set_visible(False)
    fig.suptitle(f"Settled error, model {model}, hand {y:.2f} m outward. Twin with 25% extra load, 0.8 Nm friction\n"
                 "– out of reach (10 mm or more even without load).  Dashed: box allowed on the robot", fontsize=12, x=.01,
                 ha="left")
    fig.savefig(folder / f"workspace_{model}.png", dpi=140, facecolor="white")


def curves(folder, model):
    rows = load(folder / f"speed_{model}.csv")
    fig, axes = plt.subplots(1, 2, figsize=(12.5, 4.8), constrained_layout=True)
    ax = axes[0]
    speeds = sorted({float(r["hand_mps"]) for r in rows})
    for color, tier, name in zip(SERIES, ("0.5", "1.0", "1.5"), ("slow", "normal", "fast")):
        y = [np.mean([float(r["rms_mm"]) for r in rows if r["side"] == "left" and r["tier"] == tier
                      and r["payload"] == "1.0" and float(r["hand_mps"]) == v]) for v in speeds]
        ax.plot(speeds, y, color=color, lw=2, marker="o", ms=8, mec="white", mew=2, label=f"{name}, {tier} rad/s")
    ax.axhline(10, color=SOFT, lw=1.5, ls=(0, (6, 4)))
    ax.text(1., 10.6, "10 mm", ha="right", va="bottom", color=SOFT)
    ax.set_title("Moving error by hand speed, correct load", loc="left", fontsize=11)
    ax.set_xlabel("Peak hand speed, 10 cm strokes (m/s)")
    ax.set_ylabel("Position RMS, left arm (mm)")
    ax.legend(frameon=False, loc="upper left")
    rows = [r for r in load(folder / f"sensitivity_{model}.csv") if r["side"] == "left"]
    ax = axes[1]
    x, y = np.array([[float(r["payload"]), float(r["hold_mm"])] for r in rows]).T
    ax.scatter((x - 1) * 100, np.minimum(y, 80), s=48, color=SERIES[0], ec="white", lw=1.2)
    ax.axhline(10, color=SOFT, lw=1.5, ls=(0, (6, 4)))
    ax.text(-10, 10.8, "10 mm", ha="left", va="bottom", color=SOFT)
    ax.set_title(f"Holding error by load mismatch, {len(rows)} random cases", loc="left", fontsize=11)
    ax.set_xlabel("Real arm load relative to the model (%)")
    ax.set_ylabel(f"Position RMS, left arm (mm). {int((y > 80).sum())} cases above 80 drawn at 80")
    for ax in axes:
        ax.grid(color=GRID, lw=1)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.set_ylim(0)
    fig.savefig(folder / f"curves_{model}.png", dpi=140, facecolor="white")


if __name__ == "__main__":
    base = Path(sys.argv[1])
    for file in sorted(base.glob("workspace_*.csv")):
        workspace(base, file.stem.split("_", 1)[1])
    for file in sorted(base.glob("sensitivity_*.csv")):
        curves(base, file.stem.split("_", 1)[1])
