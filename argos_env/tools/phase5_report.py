#!/usr/bin/env python3
"""Phase 5 report: distance covered by one or more runs versus two references.

References, computed from the run's formations.csv (drone i starts on pad slot i):
  preassigned  drone i flies to slot i of every formation (the Phase 1 assignment)
  optimal      sum over formations of the minimum-cost matching between consecutive
               formations' slot sets (exact: the whole-show optimum decomposes by stage)

Writes results/phase5_summary.csv and <run>/plots/phase5_distance.png.

  tools/phase5_report.py results/p5_cbba --segment-time 25 --start-offset 45
"""
import argparse, csv, json, os
import numpy as np

ENV = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def hungarian(cost):
    """Minimum-cost perfect matching on a square matrix (O(n^3)); returns total cost."""
    n = cost.shape[0]
    u = np.zeros(n + 1); v = np.zeros(n + 1); p = np.zeros(n + 1, int); way = np.zeros(n + 1, int)
    for i in range(1, n + 1):
        p[0] = i; j0 = 0
        minv = np.full(n + 1, np.inf); used = np.zeros(n + 1, bool)
        while True:
            used[j0] = True; i0 = p[j0]; delta = np.inf; j1 = 0
            for j in range(1, n + 1):
                if not used[j]:
                    cur = cost[i0 - 1, j - 1] - u[i0] - v[j]
                    if cur < minv[j]: minv[j] = cur; way[j] = j0
                    if minv[j] < delta: delta = minv[j]; j1 = j
            for j in range(n + 1):
                if used[j]: u[p[j]] += delta; v[j] -= delta
                else: minv[j] -= delta
            j0 = j1
            if p[j0] == 0: break
        while True:
            j1 = way[j0]; p[j0] = p[j1]; j0 = j1
            if j0 == 0: break
    return float(sum(cost[p[j] - 1, j - 1] for j in range(1, n + 1)))


def load_formations(path):
    data = {}; names = {}
    with open(path) as fh:
        for r in csv.DictReader(fh):
            f = int(r["formation"]); names[f] = r["name"]
            data.setdefault(f, {})[int(r["slot"])] = (float(r["x"]), float(r["y"]), float(r["z"]))
    return [names[f] for f in sorted(data)], [np.array([data[f][i] for i in sorted(data[f])]) for f in sorted(data)]


def load_traj(path):
    raw = np.loadtxt(path, delimiter=",", skiprows=1)
    n = int(raw[:, 2].max()) + 1
    return raw[::n, 1], raw[:, 3:6].reshape(-1, n, 3)


def report(run, seg, off, plot):
    names, forms = load_formations(os.path.join(run, "formations.csv"))
    s = json.load(open(os.path.join(run, "summary.json")))
    times, pos = load_traj(os.path.join(run, "trajectory.csv"))
    F = len(forms) - 1
    pre = [sum(np.linalg.norm(forms[f][i] - forms[f - 1][i]) for i in range(len(forms[0]))) for f in range(1, F + 1)]
    opt = [hungarian(np.linalg.norm(forms[f - 1][:, None] - forms[f][None], axis=2)) for f in range(1, F + 1)]
    step = np.linalg.norm(np.diff(pos, axis=0), axis=2).sum(axis=1)       # distance moved by all drones per log interval
    mid = 0.5 * (times[1:] + times[:-1])
    flown = [float(step[(mid >= off + (f - 1) * seg) & (mid < off + f * seg)].sum()) for f in range(1, F + 1)]
    filled = []
    for f in range(1, F + 1):
        k = max(0, np.searchsorted(times, off + f * seg, side="right") - 1)
        d = np.linalg.norm(pos[k][:, None] - forms[f][None], axis=2)
        filled.append(float((d.min(axis=0) < 0.3).mean()))
    row = {
        "run": os.path.basename(os.path.normpath(run)),
        "total_flown_m": round(s["path_length_total"], 1),
        "optimal_m": round(sum(opt), 1),
        "preassigned_m": round(sum(pre), 1),
        "excess_vs_optimal_pct": round(100 * (s["path_length_total"] / sum(opt) - 1), 1),
        "saving_vs_preassigned_pct": round(100 * (1 - s["path_length_total"] / sum(pre)), 1),
        "min_completion": round(min(filled), 3),
        "drone_collisions": s["drone_collisions"],
        "wall_collisions": s["wall_collisions"],
    }
    if "plan_valid" in s:
        row.update(plan_valid=s["plan_valid"], plan_last_bundle_change_s=s["plan_last_bundle_change_s"], fallback_picks=s["fallback_picks"])
    if plot:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        out = os.path.join(run, "plots"); os.makedirs(out, exist_ok=True)
        x = np.arange(F); w = 0.27
        fig, ax = plt.subplots(figsize=(10, 4.3))
        ax.bar(x - w, pre, w, label="preassigned (slot = id)", color="0.65")
        ax.bar(x, flown, w, label=f"this run ({row['total_flown_m']} m)", color="tab:blue")
        ax.bar(x + w, opt, w, label="optimal matching", color="tab:green")
        ax.set_xticks(x); ax.set_xticklabels([f"{f}: {names[f]}" for f in range(1, F + 1)], rotation=25)
        ax.set_ylabel("distance flown by all drones (m)")
        ax.set_title(f"{row['run']}: total {row['total_flown_m']} m  |  optimal {row['optimal_m']} m  |  preassigned {row['preassigned_m']} m")
        ax.legend(); fig.tight_layout(); fig.savefig(os.path.join(out, "phase5_distance.png"), dpi=100); plt.close(fig)
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--segment-time", type=float, default=25.0)
    ap.add_argument("--start-offset", type=float, default=0.0, help="seconds before the show clock starts (planning time)")
    ap.add_argument("--csv", default=os.path.join(ENV, "results", "phase5_summary.csv"))
    ap.add_argument("--no-plot", action="store_true")
    a = ap.parse_args()
    rows = [report(r, a.segment_time, a.start_offset, not a.no_plot) for r in a.runs]
    keys = list(dict.fromkeys(k for r in rows for k in r))
    for r in rows:
        print(f"== {r['run']}")
        for k in keys[1:]: print(f"  {k:28s} {r.get(k, '')}")
    os.makedirs(os.path.dirname(a.csv), exist_ok=True)
    with open(a.csv, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys); w.writeheader(); w.writerows(rows)
    print(f"wrote {a.csv}")
    if not a.no_plot: print("plot: <run>/plots/phase5_distance.png")


if __name__ == "__main__":
    main()
