#!/usr/bin/env python3
"""Render a run from tools/run.py as 3D figures: a still per formation and an optional animation.

Uses the logged ground-truth trajectory, so it works for any run (headless or not).

Examples:
  tools/render.py results/naive_goto --segment-time 25
  tools/render.py results/naive_goto --segment-time 25 --gif --gif-step 1.0
"""
import argparse
import csv
import json
import os

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation

ELEV, AZIM = 34, -58
TRAIL_S = 3.0


def load(run):
    raw = np.loadtxt(os.path.join(run, "trajectory.csv"), delimiter=",", skiprows=1)
    n = int(raw[:, 2].max()) + 1
    times = raw[::n, 1]
    pos = raw[:, 3:6].reshape(len(times), n, 3)
    names = {}
    with open(os.path.join(run, "formations.csv")) as fh:
        for r in csv.DictReader(fh):
            names[int(r["formation"])] = r["name"]
    with open(os.path.join(run, "config.json")) as fh:
        room = [float(v) for v in json.load(fh)["room"].split(",")]
    return times, pos, [names[f] for f in sorted(names)], room


def draw_room(ax, room, elev=ELEV, azim=AZIM):
    hx, hy, hz = room[0] / 2, room[1] / 2, room[2]
    # floor grid
    for v in np.arange(-hx, hx + 1e-9, 2.0):
        ax.plot([v, v], [-hy, hy], [0, 0], color="0.88", lw=0.6, zorder=0)
    for v in np.arange(-hy, hy + 1e-9, 2.0):
        ax.plot([-hx, hx], [v, v], [0, 0], color="0.88", lw=0.6, zorder=0)
    # room edges
    c = np.array([[x, y, z] for z in (0, hz) for y in (-hy, hy) for x in (-hx, hx)])
    for a in range(8):
        for b in range(a + 1, 8):
            if np.sum(c[a] != c[b]) == 1:
                ax.plot(*zip(c[a], c[b]), color="0.55", lw=0.9, zorder=0)
    ax.set_xlim(-hx, hx); ax.set_ylim(-hy, hy); ax.set_zlim(0, hz)
    ax.set_box_aspect((room[0], room[1], room[2]))
    ax.set_axis_off()
    ax.view_init(elev=elev, azim=azim)


def draw_drones(ax, times, pos, k, colors):
    t = times[k]
    k0 = np.searchsorted(times, t - TRAIL_S)
    for i in range(pos.shape[1]):
        tr = pos[k0:k + 1, i]
        if len(tr) > 1:
            ax.plot(tr[:, 0], tr[:, 1], tr[:, 2], color=colors[i], lw=0.8, alpha=0.45)
    p = pos[k]
    ax.scatter(p[:, 0], p[:, 1], p[:, 2], s=30, c=colors, depthshade=False,
               edgecolors="k", linewidths=0.3, zorder=5)
    # shadows on the floor help read height
    ax.scatter(p[:, 0], p[:, 1], np.zeros(len(p)), s=6, c="0.7", depthshade=False, zorder=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--segment-time", type=float, required=True,
                    help="seconds per formation; each still is taken 1 s before its window ends")
    ap.add_argument("--start-offset", type=float, default=0.0,
                    help="seconds before the show clock starts (e.g. Phase 5 planning time on the pad)")
    ap.add_argument("--out", help="still image path (default <run>/plots/formations.png)")
    ap.add_argument("--cols", type=int, default=4)
    ap.add_argument("--include-land", action="store_true", help="also show formations named 'land'")
    ap.add_argument("--gif", action="store_true", help="also write <run>/plots/show.gif")
    ap.add_argument("--gif-step", type=float, default=1.0, help="seconds between animation frames")
    args = ap.parse_args()

    times, pos, names, room = load(args.run)
    colors = plt.cm.turbo(np.linspace(0.05, 0.95, pos.shape[1]))
    os.makedirs(os.path.join(args.run, "plots"), exist_ok=True)

    # Still: launch pad, then each formation at the end of its window
    shots = [(0.0, f"0  {names[0]}")]
    for f in range(1, len(names)):
        if names[f] == "land" and not args.include_land:
            continue  # same picture as the launch pad
        t = args.start_offset + f * args.segment_time - 1.0
        if t <= times[-1]:
            shots.append((t, f"{f}  {names[f]}"))
    rows = int(np.ceil(len(shots) / args.cols))
    fig = plt.figure(figsize=(3.6 * args.cols, 2.9 * rows))
    for j, (t, title) in enumerate(shots):
        ax = fig.add_subplot(rows, args.cols, j + 1, projection="3d")
        k = int(np.argmin(np.abs(times - t)))
        flat = np.ptp(pos[k, :, 2]) < 0.5  # horizontal shapes read better from above
        draw_room(ax, room, *((62, -90) if flat else (ELEV, AZIM)))
        draw_drones(ax, times, pos, k, colors)
        ax.set_title(f"{title}   t = {t:.0f} s", fontsize=11, y=0.92)
    fig.subplots_adjust(left=0, right=1, bottom=0, top=1, wspace=0, hspace=0)
    out = args.out or os.path.join(args.run, "plots", "formations.png")
    fig.savefig(out, dpi=110, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)
    print(f"wrote {out}")

    if args.gif:
        fig = plt.figure(figsize=(6.4, 4.4))
        ax = fig.add_subplot(projection="3d")
        fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
        ks = [int(np.argmin(np.abs(times - t))) for t in np.arange(0, times[-1], args.gif_step)]

        def frame(k):
            ax.cla()
            draw_room(ax, room)
            draw_drones(ax, times, pos, k, colors)
            if times[k] < args.start_offset:
                ax.set_title(f"t = {times[k]:5.1f} s    planning on the pad", fontsize=11, y=0.95)
                return
            f = min(int((times[k] - args.start_offset) // args.segment_time) + 1, len(names) - 1)
            ax.set_title(f"t = {times[k]:5.1f} s    target: {names[f]}", fontsize=11, y=0.95)

        anim = animation.FuncAnimation(fig, frame, frames=ks)
        gif = os.path.join(args.run, "plots", "show.gif")
        anim.save(gif, writer=animation.PillowWriter(fps=10))
        plt.close(fig)
        print(f"wrote {gif}")


if __name__ == "__main__":
    main()
