#!/usr/bin/env python3
"""Summarize the Phase 1 sweeps run by experiments/phase1.sh.

Writes docs/phase1/crossing.png, docs/phase1/spacing.png and docs/phase1/summary.csv,
and prints the tables as Markdown.
"""
import csv
import glob
import os
import re
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ENV = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ENV, "tools"))
from analyze import analyze, load_formations  # noqa: E402

RESULTS = os.path.join(ENV, "results", "phase1")
OUT = os.path.join(ENV, "docs", "phase1")
TOL = 0.3
CROSSING_DISTANCE = 7.0      # every drone flies across a 3.5 m sphere
PROTECTED = 0.9              # 2 x ORCA radius
COLLISION = 0.7

# Validated categorical pair (dataviz reference palette, slots 1-2) and chart ink
ORCA_COLOR, STRAIGHT_COLOR = "#2a78d6", "#eb6834"
INK, MUTED, GRID, AXIS = "#0b0b0b", "#898781", "#e1e0d9", "#c3c2b7"


def style():
    plt.rcParams.update({
        "figure.facecolor": "#fcfcfb", "axes.facecolor": "#fcfcfb",
        "axes.edgecolor": AXIS, "axes.labelcolor": INK, "axes.titlesize": 11,
        "axes.titleweight": "bold", "axes.titlelocation": "left", "axes.grid": True,
        "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False,
        "axes.spines.right": False, "xtick.color": MUTED, "ytick.color": MUTED,
        "font.size": 9.5, "legend.frameon": False,
    })


def collect():
    rows = []
    for run in sorted(glob.glob(os.path.join(RESULTS, "*_s[0-9]"))):
        name = os.path.basename(run)
        m = re.match(r"(crossing|spacing)_(n|s)([\d.]+)_(orca|naive)_s(\d+)", name)
        if not m or not os.path.exists(os.path.join(run, "summary.json")):
            continue
        sweep, _, value, method, seed = m.groups()
        duration = 90.0 if sweep == "crossing" else 40.0
        r = analyze(run, TOL, duration, plot=False)
        target, slots = load_formations(os.path.join(run, "formations.csv"))[1]
        d = np.linalg.norm(slots[:, None] - slots[None], axis=2)
        np.fill_diagonal(d, np.inf)
        rows.append({
            "sweep": sweep, "method": method, "seed": int(seed),
            "drones": r["drones"], "spacing_m": round(float(d.min()), 2),
            "collisions": r["drone_collisions"], "min_sep_m": r["min_separation_m"],
            "path_m": r["path_mean_m"],
            "t_mean_s": r.get(f"t_mean_1_{target}", ""), "t_last_s": r.get(f"t_last_1_{target}", ""),
            "at_slot": r.get(f"own_end_1_{target}", ""),
        })
    return rows


def num(v):
    return np.nan if v == "" else float(v)


def group(rows, sweep, method, key):
    """x -> list of rows, for one sweep and method"""
    out = {}
    for r in rows:
        if r["sweep"] == sweep and r["method"] == method:
            out.setdefault(r[key], []).append(r)
    return dict(sorted(out.items()))


def series(groups, field):
    """x, mean, min, max of a field across seeds"""
    xs, mean, lo, hi = [], [], [], []
    for x, rs in groups.items():
        v = np.array([num(r[field]) for r in rs])
        xs.append(x)
        mean.append(np.nanmean(v) if np.any(~np.isnan(v)) else np.nan)
        lo.append(np.nanmin(v) if np.any(~np.isnan(v)) else np.nan)
        hi.append(np.nanmax(v) if np.any(~np.isnan(v)) else np.nan)
    return np.array(xs, float), np.array(mean), np.array(lo), np.array(hi)


def plot_line(ax, groups, field, color, marker, label, scale=1.0):
    x, m, lo, hi = series(groups, field)
    m, lo, hi = m * scale, lo * scale, hi * scale
    ax.plot(x, m, color=color, lw=2, marker=marker, ms=6, label=label,
            markeredgecolor="#fcfcfb", markeredgewidth=1.2)
    if np.any(hi > lo):
        ax.vlines(x, lo, hi, color=color, lw=1, alpha=0.6)
    return x, m


def label_end(ax, x, y, text):
    ok = ~np.isnan(y)
    if ok.any():
        ax.annotate(text, (x[ok][-1], y[ok][-1]), xytext=(6, 0), textcoords="offset points",
                    va="center", color=INK, fontsize=9)


def reference(ax, y, text, horizontal=True):
    if horizontal:
        ax.axhline(y, color=MUTED, lw=1, ls=(0, (4, 3)))
        ax.annotate(text, (1.0, y), xycoords=("axes fraction", "data"), xytext=(-2, 3),
                    textcoords="offset points", ha="right", va="bottom", color=MUTED, fontsize=8.5)
    else:
        ax.axvline(y, color=MUTED, lw=1, ls=(0, (4, 3)))
        ax.annotate(text, (y, 0.0), xycoords=("data", "axes fraction"), xytext=(3, 3),
                    textcoords="offset points", ha="left", va="bottom", color=MUTED, fontsize=8.5)


def crossing_figure(rows):
    orca = group(rows, "crossing", "orca", "drones")
    straight = group(rows, "crossing", "naive", "drones")
    fig, axes = plt.subplots(2, 2, figsize=(10, 7))
    ax = axes[0, 0]
    x, y = plot_line(ax, orca, "t_last_s", ORCA_COLOR, "o", "ORCA")
    label_end(ax, x, y, "ORCA")
    x, y = plot_line(ax, straight, "t_last_s", STRAIGHT_COLOR, "s", "Straight line")
    label_end(ax, x, y, "Straight line")
    ax.set_title("Time until the last drone arrives")
    ax.set_ylabel("seconds"); ax.set_ylim(bottom=0)

    ax = axes[0, 1]
    _, y = plot_line(ax, orca, "path_m", ORCA_COLOR, "o", "ORCA", 1 / CROSSING_DISTANCE)
    reference(ax, 1.0, "straight line")
    ax.set_title("Distance flown per drone ÷ straight-line distance")
    ax.set_ylabel("ratio"); ax.set_ylim(0.9, max(1.6, np.nanmax(y) * 1.1))

    ax = axes[1, 0]
    x, y = plot_line(ax, orca, "collisions", ORCA_COLOR, "o", "ORCA")
    label_end(ax, x, y, "ORCA")
    x, y = plot_line(ax, straight, "collisions", STRAIGHT_COLOR, "s", "Straight line")
    label_end(ax, x, y, "Straight line")
    ax.set_yscale("symlog", linthresh=1); ax.set_ylim(bottom=0)
    ax.set_title("Collisions per run")
    ax.set_ylabel("count (log scale above 1)")

    ax = axes[1, 1]
    plot_line(ax, orca, "min_sep_m", ORCA_COLOR, "o", "ORCA")
    reference(ax, PROTECTED, "protected distance 0.9 m")
    reference(ax, COLLISION, "collision distance 0.7 m")
    ax.set_title("Closest approach between any two drones")
    ax.set_ylabel("metres"); ax.set_ylim(0.5, 1.0)

    for a in axes.flat:
        a.set_xlabel("drones crossing a 3.5 m sphere")
        a.set_xticks(sorted(orca))
    for a in (axes[0, 0], axes[1, 0]):
        a.legend(loc="upper left")
    fig.suptitle("Phase 1, crossing traffic: N drones swap to the antipodal point "
                 "(mean of 3 seeds, bars show min-max)", x=0.01, ha="left", fontsize=10, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(os.path.join(OUT, "crossing.png"), dpi=120)
    plt.close(fig)


def spacing_figure(rows):
    orca = group(rows, "spacing", "orca", "spacing_m")
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.6))
    ax = axes[0]
    plot_line(ax, orca, "at_slot", ORCA_COLOR, "o", "ORCA", 100)
    reference(ax, PROTECTED, "protected 0.9 m", horizontal=False)
    reference(ax, COLLISION, "collision 0.7 m", horizontal=False)
    ax.set_title("Drones at their slot after 40 s")
    ax.set_ylabel("percent"); ax.set_ylim(0, 105)
    ax = axes[1]
    plot_line(ax, orca, "t_mean_s", ORCA_COLOR, "o", "ORCA")
    reference(ax, PROTECTED, "protected 0.9 m", horizontal=False)
    ax.set_title("Mean time to reach the slot (drones that did)")
    ax.set_ylabel("seconds"); ax.set_ylim(bottom=0)
    for a in axes:
        a.set_xlabel("distance between neighboring ring slots (m)")
    fig.suptitle("Phase 1, formation density: 50 drones from the launch pad to a ring "
                 "(ORCA, mean of 3 seeds)", x=0.01, ha="left", fontsize=10, color=INK)
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(os.path.join(OUT, "spacing.png"), dpi=120)
    plt.close(fig)


def markdown(rows, sweep, key, fields):
    print(f"\n### {sweep}\n")
    head = [key, "method"] + [f for f, _ in fields]
    print("| " + " | ".join(head) + " |")
    print("|" + "---|" * len(head))
    for method in ("orca", "naive"):
        for x, rs in group(rows, sweep, method, key).items():
            cells = [str(x), "ORCA" if method == "orca" else "straight line"]
            for f, fmt in fields:
                v = np.array([num(r[f]) for r in rs])
                if np.all(np.isnan(v)):
                    cells.append("never")
                else:
                    cells.append(fmt.format(np.nanmean(v)) + ("" if not np.any(np.isnan(v)) else "*"))
            print("| " + " | ".join(cells) + " |")


def main():
    rows = collect()
    if not rows:
        sys.exit(f"no runs in {RESULTS}; run experiments/phase1.sh first")
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "summary.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)
    style()
    crossing_figure(rows)
    spacing_figure(rows)
    markdown(rows, "crossing", "drones", [("spacing_m", "{:.2f}"), ("collisions", "{:.1f}"),
                                          ("min_sep_m", "{:.2f}"), ("t_mean_s", "{:.1f}"),
                                          ("t_last_s", "{:.1f}"), ("path_m", "{:.1f}")])
    markdown(rows, "spacing", "spacing_m", [("collisions", "{:.1f}"), ("min_sep_m", "{:.2f}"),
                                             ("at_slot", "{:.2f}"), ("t_mean_s", "{:.1f}"),
                                             ("t_last_s", "{:.1f}")])
    print("\n* some seeds never finished; mean over the ones that did")
    print(f"wrote {OUT}/crossing.png, spacing.png, summary.csv")


if __name__ == "__main__":
    main()
