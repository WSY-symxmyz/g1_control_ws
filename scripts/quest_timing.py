"""Packet timing and head-coupling report from packets.csv files."""
import csv
import json
from pathlib import Path
import sys

import numpy as np


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) if r[k] else np.nan for r in rows]) for k in rows[0]} if rows else {}


def spread(x):
    x = np.asarray(x)[np.isfinite(x)]
    if not len(x):
        return None
    return dict(p50=round(float(np.percentile(x, 50)), 2), p95=round(float(np.percentile(x, 95)), 2),
                p99=round(float(np.percentile(x, 99)), 2), max=round(float(x.max()), 2))


def bursts(start, quiet=4.):
    """Group stalls and report the usual spacing between groups."""
    first = []
    last = -np.inf
    for t in start:
        if t - last > quiet:
            first.append(float(t))
        last = t
    gaps = np.diff(first)
    return dict(groups=len(first), starts_s=[round(x, 1) for x in first[:20]],
                spacing_s=round(float(np.median(gaps)), 2) if len(gaps) else None,
                spacing_spread_s=round(float(np.std(gaps)), 2) if len(gaps) else None)


def timing(d, control_hz=60.):
    rx, seq = d["rx_ns"] * 1e-9, d["seq"]
    # Sequence restarts belong to different sessions.
    ok = np.diff(seq) > 0
    gap, step = np.diff(rx)[ok] * 1e3, np.diff(seq)[ok]
    age = (d["rx_ns"] - (d["sample_ns"] - d["offset_ns"])) * 1e-6
    ticks = np.arange(rx[0], rx[-1], 1 / control_hz)
    newest = np.searchsorted(rx, ticks, side="right") - 1
    captured = (d["sample_ns"] - d["offset_ns"]) * 1e-9
    stall = rx[:-1][ok][gap > 60] - rx[0]
    return dict(
        seconds=round(float(rx[-1] - rx[0]), 1), packets=len(rx),
        hz=round((len(rx) - 1) / float(rx[-1] - rx[0]), 2),
        lost=int(np.sum(step - 1)), sessions=int(1 + np.sum(~ok)),
        arrival_interval_ms=spread(gap),
        capture_interval_ms=spread(np.diff(d["sample_ns"])[ok] * 1e-6),
        # Relative to the fastest arrival for ADB, absolute within RTT/2 for UDP.
        transit_ms=spread(age), rtt_ms=spread(d["rtt_ns"] * 1e-6),
        control_age_ms=spread((ticks - captured[newest]) * 1e3),
        repeated_ticks=round(float(np.mean(np.diff(newest) == 0)), 3),
        skipped_max=int(np.max(np.diff(newest), initial=0)),
        stalls_over_60ms=int(len(stall)), stall_groups=bursts(stall))


def coupling(d):
    """With both controllers resting, compare frozen and head-relative motion."""
    from scipy.spatial.transform import Rotation
    head = Rotation.from_quat(np.stack([d[k] for k in ("hqx", "hqy", "hqz", "hqw")], 1))
    hp = np.stack([d[k] for k in ("hx", "hy", "hz")], 1)
    rel = head[0].inv() * head
    out = dict(head_turn_deg=round(float(np.degrees(rel.magnitude()).max()), 1),
               head_move_mm=round(float(np.ptp(hp, axis=0).max() * 1e3), 1))
    for side in "lr":
        p = np.stack([d[side + k] for k in "xyz"], 1)
        coupled = head.inv().apply(p - hp)
        for name, x in (("frozen", p), ("head_relative", coupled)):
            e = np.linalg.norm(x - np.median(x, axis=0), axis=1) * 1e3
            out[f"{side}_{name}_rms_mm"] = round(float(np.sqrt(np.mean(e**2))), 2)
    return out


if __name__ == "__main__":
    for name in sys.argv[1:]:
        data = load(name)
        if len(data.get("seq", ())) < 10:
            print(name, "has too few packets")
            continue
        result = timing(data)
        Path(name).with_suffix(".json").write_text(json.dumps(result, indent=2) + "\n")
        print(name, json.dumps(result, indent=2))
