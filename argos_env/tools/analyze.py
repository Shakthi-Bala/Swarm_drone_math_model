#!/usr/bin/env python3
"""Summarize and plot one or more runs from tools/run.py.

Two completion measures, both from ground truth:
  occupancy  a slot is filled when any drone is within --tol of it; independent
             of who was assigned where (Phases 2-5)
  own slot   drone i is within --tol of slot i, its preassigned slot (Phase 1)

With --segment-time, both are reported at the end of each formation's time window
(the schedule of lib/show.bzz: show_formation_at()), together with arrival times
counted from the window start:
  t_full_F   first time every slot is occupied
  t_mean_F   mean time a drone first reaches its own slot (drones that arrive)
  t_last_F   first time every drone is at its own slot
Occupancy can be complete from the start when drones swap places, which is why
Phase 1 should use the own-slot times.

Examples:
  tools/analyze.py results/naive_goto
  tools/analyze.py results/p1_* --segment-time 25 --csv results/compare.csv
"""
import argparse
import csv
import json
import os

import numpy as np


def load_formations(path):
    data = {}
    names = {}
    with open(path) as fh:
        for r in csv.DictReader(fh):
            f = int(r["formation"])
            names[f] = r["name"]
            data.setdefault(f, {})[int(r["slot"])] = (float(r["x"]), float(r["y"]), float(r["z"]))
    return [(names[f], np.array([data[f][i] for i in sorted(data[f])])) for f in sorted(data)]


def load_trajectory(path):
    raw = np.loadtxt(path, delimiter=",", skiprows=1)
    ticks = np.unique(raw[:, 0])
    n = int(raw[:, 2].max()) + 1
    pos = raw[:, 3:6].reshape(len(ticks), n, 3)
    times = raw[::n, 1]
    return times, pos


def completion(pos, slots, tol):
    """Fraction of slots with a drone within tol, for every logged time."""
    d = np.linalg.norm(pos[:, :, None, :] - slots[None, None, :, :], axis=3)  # T x drones x slots
    return (d.min(axis=1) < tol).mean(axis=1)


def at_own_slot(pos, slots, tol):
    """T x drones booleans: drone i within tol of slot i."""
    return np.linalg.norm(pos - slots[None, :, :], axis=2) < tol


def first_time(mask, times, t0, t1):
    idx = np.nonzero(mask & (times >= t0) & (times <= t1))[0]
    return round(float(times[idx[0]] - t0), 1) if len(idx) else ""


def analyze(run, tol, seg_time, plot, offset=0.0):
    with open(os.path.join(run, "summary.json")) as fh:
        s = json.load(fh)
    forms = load_formations(os.path.join(run, "formations.csv"))
    times, pos = load_trajectory(os.path.join(run, "trajectory.csv"))
    metrics = np.loadtxt(os.path.join(run, "metrics.csv"), delimiter=",", skiprows=1, ndmin=2)
    comp = {f: completion(pos, slots, tol) for f, (_, slots) in enumerate(forms) if f > 0}
    own = {f: at_own_slot(pos, slots, tol) for f, (_, slots) in enumerate(forms)
           if f > 0 and len(slots) == pos.shape[1]}

    row = {
        "run": os.path.basename(os.path.normpath(run)),
        "drones": s["num_drones"],
        "time_s": s["time"],
        "drone_collisions": s["drone_collisions"],
        "wall_collisions": s["wall_collisions"],
        "min_separation_m": round(s["min_separation"], 3),
        "path_mean_m": round(s["path_length_mean"], 2),
        "path_total_m": round(s["path_length_total"], 1),
    }
    for f, c in comp.items():
        name = forms[f][0]
        row[f"best_{f}_{name}"] = round(float(c.max()), 3)
        if seg_time:
            end = offset + f * seg_time
            k = np.searchsorted(times, end, side="right") - 1
            start = offset + (f - 1) * seg_time
            row[f"end_{f}_{name}"] = round(float(c[k]), 3) if 0 <= k < len(times) else ""
            row[f"t_full_{f}_{name}"] = first_time(c >= 1.0, times, start, end)
            if f in own:
                o = own[f]
                row[f"own_end_{f}_{name}"] = round(float(o[k].mean()), 3) if 0 <= k < len(times) else ""
                arrivals = [first_time(o[:, i], times, start, end) for i in range(o.shape[1])]
                arrived = [a for a in arrivals if a != ""]
                row[f"t_mean_{f}_{name}"] = round(float(np.mean(arrived)), 1) if arrived else ""
                row[f"t_last_{f}_{name}"] = first_time(o.all(axis=1), times, start, end)

    if plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        out = os.path.join(run, "plots")
        os.makedirs(out, exist_ok=True)
        fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
        ax[0].plot(metrics[:, 1], metrics[:, 2])
        ax[0].axhline(s["collision_distance"], color="r", ls="--", label="collision distance")
        ax[0].set_ylabel("min separation (m)"); ax[0].legend()
        ax[1].plot(metrics[:, 1], metrics[:, 4], label="drone-drone")
        ax[1].plot(metrics[:, 1], metrics[:, 5], label="drone-wall")
        ax[1].set_ylabel("cumulative collisions"); ax[1].legend()
        for f, c in comp.items():
            ax[2].plot(times, c, label=f"{f}: {forms[f][0]}")
        if seg_time:
            for f in comp:
                ax[2].axvline(offset + f * seg_time, color="0.8", lw=0.8)
        ax[2].set_ylabel(f"completion (tol {tol} m)"); ax[2].set_xlabel("time (s)")
        ax[2].set_ylim(0, 1.05); ax[2].legend(ncol=4, fontsize=8)
        fig.tight_layout(); fig.savefig(os.path.join(out, "timeline.png"), dpi=90); plt.close(fig)

        # top and side views of all trajectories
        fig, ax = plt.subplots(1, 2, figsize=(12, 5.5))
        for i in range(pos.shape[1]):
            ax[0].plot(pos[:, i, 0], pos[:, i, 1], lw=0.5)
            ax[1].plot(pos[:, i, 0], pos[:, i, 2], lw=0.5)
        ax[0].set_title("top view (x, y)"); ax[1].set_title("side view (x, z)")
        for a in ax:
            a.set_aspect("equal")
        fig.tight_layout(); fig.savefig(os.path.join(out, "paths.png"), dpi=90); plt.close(fig)
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="results folders")
    ap.add_argument("--tol", type=float, default=0.3, help="slot filled if a drone is this close (m)")
    ap.add_argument("--segment-time", type=float, help="seconds per formation in the show schedule")
    ap.add_argument("--start-offset", type=float, default=0.0,
                    help="seconds before the show clock starts (e.g. Phase 5 planning time on the pad)")
    ap.add_argument("--csv", help="also write the table to this CSV")
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args()

    rows = [analyze(r, args.tol, args.segment_time, not args.no_plot, args.start_offset) for r in args.runs]
    keys = list(dict.fromkeys(k for r in rows for k in r))
    for r in rows:
        print(f"== {r['run']}")
        for k in keys[1:]:
            print(f"  {k:28s} {r.get(k, '')}")
    if args.csv:
        with open(args.csv, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader(); w.writerows(rows)
        print(f"wrote {args.csv}")
    if not args.no_plot:
        print("plots: <run>/plots/timeline.png, <run>/plots/paths.png")


if __name__ == "__main__":
    main()
