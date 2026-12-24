"""Tracking error figure of one quest_robot.sh run, simulated or real.

Usage: quest_error_plot.py RUN_FOLDER   (run inside the XR environment)
Splits the error into what the arm cannot reach and what it still has to catch up.
Writes tracking_error.png and tracking_error.json into the run folder. The drawing runs
in the system Python, because its matplotlib does not work with the NumPy of the XR environment.
"""
import csv
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

HAND, ARM, FAR, INK, MUTED, GRID = "#f47230", "#257de0", "#c2c2c2", "#191919", "#666666", "#e7e7e7"
SIDES = ("左手（带夹爪）", "右手（无夹爪）")
STEP = 3
# Inside the arm controller's own limits, as in quest_robot.launch.py.
LIMIT = np.array([2.48, 1.98, 2.48, 1.98, 1.98] * 2)


def analyse(folder):
    sys.path.insert(0, str(Path(__file__).parent))
    from quest_robot_eval import load
    from g1_xr_teleop.clearance import Clearance
    from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK
    head, rows, robot = load(folder)
    ik = NativeOptimizationIK("G1ARM5", urdf_model=head["model"], max_output_step_rad=3., filter_weights=(1.,),
                              regularization_weight=.001, smooth_weight=.001, rotation_weight=.1,
                              min_abduction_rad=.06, joint_lower=-LIMIT, joint_upper=LIMIT)
    clearance = Clearance(head["model"])
    rows = rows[::STEP]
    tick = np.array([r["tick"] for r in rows])
    q = np.stack([np.interp(tick, robot["t"], c) for c in robot["q"].T], 1)
    n = len(rows)
    out = dict(t=tick - tick[0], hand=np.full((n, 2, 3), np.nan), arm=np.zeros((n, 2, 3)),
               best=np.full((n, 2, 3), np.nan), turn=np.full((n, 2), np.nan), gap=np.zeros((n, 2)),
               paused=np.array([any("jump" in x for x in r["reasons"]) for r in rows]))
    solution = q[0]
    for i, row in enumerate(rows):
        now = ik.forward_kinematics(q[i])
        out["gap"][i] = clearance(q[i])[0]
        goals = []
        for s in (0, 1):
            out["arm"][i, s] = now[s][:3, 3]
            target, hands = row["targets"][s], row.get("hands")
            if target is None or not hands:
                goals.append(now[s])
                continue
            goal = np.array(target)
            turn = (np.trace(goal[:3, :3].T @ now[s][:3, :3]) - 1) / 2
            out["turn"][i, s] = np.degrees(np.arccos(np.clip(turn, -1, 1)))
            goal[:3, 3] = out["hand"][i, s] = hands[s]
            goals.append(goal)
        if np.isnan(out["hand"][i]).all():
            solution = q[i]
            continue
        for _ in range(3):
            last, solution = solution, np.array(ik.solve_ik(*goals, solution)[0])
            if np.abs(solution - last).max() < 1e-3:
                break
        for s, pose in enumerate(ik.forward_kinematics(solution)):
            if not np.isnan(out["hand"][i, s, 0]):
                out["best"][i, s] = pose[:3, 3]
    out["head"] = head_shift(folder, rows, out["hand"])
    return head, out


def head_shift(folder, rows, hand):
    """Horizontal head displacement since the first grip, in metres."""
    from g1_xr_teleop.operator_frame import BASIS
    with open(folder / "packets.csv") as f:
        packets = {int(p["seq"]): p for p in csv.DictReader(f)}
    def raw(key):
        return np.array([BASIS @ [float(packets[r["link"]["seq"]][key + a]) for a in "xyz"]
                         if r["link"].get("seq") in packets else [np.nan] * 3 for r in rows])
    head = raw("h")
    grips = np.flatnonzero(~np.isnan(hand).all((1, 2)))
    return np.linalg.norm((head - head[grips[0]])[:, :2], axis=1) if len(grips) else np.zeros(len(rows))


def spans(ax, t, mask, **style):
    edges = np.flatnonzero(np.diff(np.r_[0, mask.astype(int), 0]))
    for a, b in edges.reshape(-1, 2):
        ax.axvspan(t[a], t[min(b, len(t) - 1)], lw=0, **style)


def draw(folder, head, d):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    plt.rcParams.update({"font.family": ["Noto Sans CJK JP", "DejaVu Sans"], "font.size": 10, "text.color": INK,
                         "axes.unicode_minus": False, "axes.edgecolor": "#c2c2c2", "axes.labelcolor": MUTED,
                         "xtick.color": MUTED, "ytick.color": MUTED})
    t = d["t"]
    on = ~np.isnan(d["hand"][..., 0])
    used = np.flatnonzero(on.any(1))
    t0, t1 = t[used[0]] - 1, t[used[-1]] + 1
    total = np.linalg.norm(d["hand"] - d["arm"], axis=2) * 1e3
    follow = np.linalg.norm(d["best"] - d["arm"], axis=2) * 1e3
    far = np.linalg.norm(d["hand"] - d["best"], axis=2) * 1e3
    fig, axes = plt.subplots(6, 2, figsize=(16, 14.5), sharex=True, sharey="row",
                             gridspec_kw=dict(height_ratios=[1, 1, 1, 1.3, .8, .55], hspace=.16, wspace=.05,
                                              left=.065, right=.99, top=.9, bottom=.04))
    labels = ("前后 (cm)\n前为正", "左右 (cm)\n左为正", "上下 (cm)\n上为正")
    stats = {}
    for s in (0, 1):
        # Average the first seconds out: the arm is still travelling to the hand.
        settled = on[:, s] & (t > t[used[0]] + 5)
        reach = settled & (far[:, s] < 15)
        stats[("left", "right")[s]] = {} if not settled.any() else {
            "total_median_mm": np.median(total[settled, s]), "total_rms_mm": np.sqrt(np.mean(total[settled, s]**2)),
            "follow_median_mm": np.median(follow[settled, s]),
            "follow_rms_mm": np.sqrt(np.mean(follow[settled, s]**2)),
            "reachable_share": reach.sum() / max(1, settled.sum()), "turn_median_deg": np.median(d["turn"][settled, s])}
        for k in range(3):
            ax = axes[k, s]
            ax.plot(t, d["hand"][:, s, k] * 100, color=HAND, lw=2)
            ax.plot(t, d["arm"][:, s, k] * 100, color=ARM, lw=2)
        ax = axes[3, s]
        ax.fill_between(t, 0, far[:, s] / 10, color=FAR, lw=0)
        ax.plot(t, total[:, s] / 10, color=ARM, lw=1.8)
        axes[4, s].plot(t, d["turn"][:, s], color=ARM, lw=1.5)
        axes[5, s].plot(t, d["head"] * 100, color=INK, lw=1.5)
        axes[5, s].axhline(10, color=MUTED, lw=1, ls=(0, (4, 3)))
        for ax in axes[:, s]:
            spans(ax, t, d["paused"], color="#ec4647", alpha=.16)
        x = stats[("left", "right")[s]]
        summary = (f"位置误差中位数 {x['total_median_mm'] / 10:.1f} cm，其中可追上的部分 "
                   f"{x['follow_median_mm'] / 10:.1f} cm") if settled.any() else "本次没有操作这只手"
        axes[0, s].set_title(f"{SIDES[s] if head['model'] == 'left' else ('左手', '右手')[s]}\n{summary}",
                             loc="left", fontsize=12, color=INK)
        axes[5, s].set_xlabel("时间 (s)")
    for ax, label in zip(axes[:, 0], (*labels, "位置误差 (cm)", "姿态误差 (°)", "头部水平\n移动 (cm)")):
        ax.set_ylabel(label)
    for ax in axes.flat:
        ax.grid(axis="y", color=GRID, lw=.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
        ax.tick_params(length=0)
        ax.set_xlim(t0, t1)
    for row in (3, 4, 5):
        axes[row, 0].set_ylim(bottom=0)
    axes[5, 0].set_ylim(0, max(12, np.nanmax(d["head"][used]) * 110))
    kind = "假机器人" if (folder / "fake").exists() else "真机"
    speed = (folder / "input.txt").read_text().split()[1] if (folder / "input.txt").exists() else ""
    fig.suptitle(f"遥操跟踪误差：{kind}，{head['model']} 模型，{speed} 档", fontsize=15, x=.012, y=.985, ha="left", color=INK)
    handles = [Line2D([], [], color=HAND, lw=2.5, label="手的目标位置"), Line2D([], [], color=ARM, lw=2.5, label="机械臂实际"),
               Patch(color=FAR, label="手臂够不到的距离")]
    if d["paused"].any():
        handles.append(Patch(color="#ec4647", alpha=.3, label="程序误停"))
    fig.legend(handles=handles, loc="upper right", ncol=len(handles), frameon=False, fontsize=11)
    fig.savefig(folder / "tracking_error.png", dpi=110, facecolor="white")
    stats["paused_s"] = float(d["paused"].sum() * np.median(np.diff(t)))
    (folder / "tracking_error.json").write_text(json.dumps(stats, indent=1, default=float))
    return stats


if __name__ == "__main__":
    run = Path(sys.argv[1])
    data = run / "tracking_error.npz"
    if "--draw" in sys.argv:
        with np.load(data) as saved:
            d = {k: saved[k] for k in saved.files}
        print(json.dumps(draw(run, dict(model=str(d.pop("model"))), d), indent=1, default=float))
    else:
        head, d = analyse(run)
        np.savez(data, model=head["model"], **d)
        sys.exit(subprocess.run(["/usr/bin/python3", "-I", __file__, str(run), "--draw"]).returncode)
