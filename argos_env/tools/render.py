#!/usr/bin/env python3
"""Render a run from tools/run.py as 3D figures: a still per formation and an optional animation.

Uses the logged ground-truth trajectory, so it works for any run (headless or not).

By default there is one still per formation, taken 1 s before its time window
ends. --times picks the snapshot times instead, which suits single-transition
scenarios; --zoom fits the view to where the drones actually flew.

Examples:
  tools/render.py results/naive_goto --segment-time 25
  tools/render.py results/naive_goto --segment-time 25 --gif --gif-step 1.0
  tools/render.py results/headon_phase1_orca --times 0,4,6,11 --trail 30 --zoom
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


def bounds(pos, room, zoom):
    """Corners of the drawn box: the room, or the flown region plus a margin."""
    hx, hy, hz = room[0] / 2, room[1] / 2, room[2]
    lo, hi = np.array([-hx, -hy, 0.0]), np.array([hx, hy, hz])
    if zoom:
        flown = pos.reshape(-1, 3)
        center = (flown.min(axis=0) + flown.max(axis=0)) / 2
        half = np.maximum((flown.max(axis=0) - flown.min(axis=0)) / 2 + 1.0, 3.0)  # never thinner than 6 m
        lo = np.maximum(lo, center - half)
        hi = np.minimum(hi, center + half)
        lo[2] = 0.0
    return lo, hi


def draw_space(ax, lo, hi, elev=ELEV, azim=AZIM):
    # floor grid, 1 m when zoomed in, 2 m for the whole room
    step = 1.0 if (hi - lo).max() < 12 else 2.0
    for v in np.arange(np.ceil(lo[0] / step) * step, hi[0] + 1e-9, step):
        ax.plot([v, v], [lo[1], hi[1]], [0, 0], color="0.88", lw=0.6, zorder=0)
    for v in np.arange(np.ceil(lo[1] / step) * step, hi[1] + 1e-9, step):
        ax.plot([lo[0], hi[0]], [v, v], [0, 0], color="0.88", lw=0.6, zorder=0)
    c = np.array([[x, y, z] for z in (lo[2], hi[2]) for y in (lo[1], hi[1]) for x in (lo[0], hi[0])])
    for a in range(8):
        for b in range(a + 1, 8):
            if np.sum(c[a] != c[b]) == 1:
                ax.plot(*zip(c[a], c[b]), color="0.55", lw=0.9, zorder=0)
    ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect(tuple(hi - lo))
    ax.set_axis_off()
    ax.view_init(elev=elev, azim=azim)


def draw_drones(ax, times, pos, k, colors, trail):
    k0 = np.searchsorted(times, times[k] - trail)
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
    ap.add_argument("--segment-time", type=float,
                    help="seconds per formation; each still is taken 1 s before its window ends")
    ap.add_argument("--start-offset", type=float, default=0.0,
                    help="seconds before the show clock starts (e.g. Phase 5 planning time on the pad)")
    ap.add_argument("--times", help="comma-separated snapshot times (s) instead of one per formation")
    ap.add_argument("--trail", type=float, default=3.0, help="seconds of trail behind each drone")
    ap.add_argument("--zoom", action="store_true", help="fit the view to the flown region")
    ap.add_argument("--elev", type=float, help="fixed camera elevation for every panel (degrees)")
    ap.add_argument("--out", help="still image path (default <run>/plots/formations.png)")
    ap.add_argument("--cols", type=int, default=4)
    ap.add_argument("--include-land", action="store_true", help="also show formations named 'land'")
    ap.add_argument("--gif", action="store_true", help="also write an animation")
    ap.add_argument("--gif-out", help="animation path (default <run>/plots/show.gif)")
    ap.add_argument("--gif-step", type=float, default=1.0, help="seconds between animation frames")
    ap.add_argument("--gif-until", type=float, help="end the animation at this time (s)")
    args = ap.parse_args()

    if not args.segment_time and not args.times:
        ap.error("give --segment-time or --times")
    times, pos, names, room = load(args.run)
    colors = plt.cm.turbo(np.linspace(0.05, 0.95, pos.shape[1]))
    lo, hi = bounds(pos, room, args.zoom)
    os.makedirs(os.path.join(args.run, "plots"), exist_ok=True)

    if args.times:
        shots = [(float(t), "") for t in args.times.split(",")]
    else:
        # launch pad, then each formation at the end of its window
        shots = [(0.0, f"0  {names[0]}")]
        for f in range(1, len(names)):
            if names[f] == "land" and not args.include_land:
                continue  # same picture as the launch pad
            t = args.start_offset + f * args.segment_time - 1.0
            if t <= times[-1]:
                shots.append((t, f"{f}  {names[f]}"))
    cols = min(args.cols, len(shots))
    rows = int(np.ceil(len(shots) / cols))
    fig = plt.figure(figsize=(3.6 * cols, 2.9 * rows))
    for j, (t, title) in enumerate(shots):
        ax = fig.add_subplot(rows, cols, j + 1, projection="3d")
        k = int(np.argmin(np.abs(times - t)))
        if args.elev is not None:
            view = (args.elev, AZIM)
        else:
            flat = np.ptp(pos[k, :, 2]) < 0.5  # horizontal shapes read better from above
            view = (62, -90) if flat else (ELEV, AZIM)
        draw_space(ax, lo, hi, *view)
        draw_drones(ax, times, pos, k, colors, args.trail)
        ax.set_title(f"{title}   t = {t:.0f} s".strip(), fontsize=11, y=0.97)
    fig.subplots_adjust(left=0, right=1, bottom=0, top=1, wspace=0, hspace=0)
    out = args.out or os.path.join(args.run, "plots", "formations.png")
    fig.savefig(out, dpi=110, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)
    print(f"wrote {out}")

    if args.gif:
        fig = plt.figure(figsize=(6.4, 4.4))
        ax = fig.add_subplot(projection="3d")
        fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
        end = min(args.gif_until, times[-1]) if args.gif_until else times[-1]
        ks = [int(np.argmin(np.abs(times - t))) for t in np.arange(0, end + 1e-9, args.gif_step)]

        def frame(k):
            ax.cla()
            draw_space(ax, lo, hi, args.elev if args.elev is not None else ELEV)
            draw_drones(ax, times, pos, k, colors, args.trail)
            title = f"t = {times[k]:5.1f} s"
            if times[k] < args.start_offset:
                title += "    planning on the pad"
            elif args.segment_time:
                f = min(int((times[k] - args.start_offset) // args.segment_time) + 1, len(names) - 1)
                title += f"    target: {names[f]}"
            ax.set_title(title, fontsize=11, y=0.95)

        anim = animation.FuncAnimation(fig, frame, frames=ks)
        gif = args.gif_out or os.path.join(args.run, "plots", "show.gif")
        anim.save(gif, writer=animation.PillowWriter(fps=10))
        plt.close(fig)
        print(f"wrote {gif}")


if __name__ == "__main__":
    main()
