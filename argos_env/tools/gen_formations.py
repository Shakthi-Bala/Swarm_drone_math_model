#!/usr/bin/env python3
"""Generate a drone-show formation file for the ARGoS environment.

Output CSV columns: formation,name,slot,x,y,z
  - formation 0 is the launch pad on the floor; drone i starts on slot i
  - slot i of every formation is drone i's preassigned target (Phase 1)
  - the room is centered on x = y = 0 with the floor at z = 0

Example:
  tools/gen_formations.py --drones 50 --shapes ring,sphere,heart,helix,land \
      --out formations/show50.csv --plot
"""
import argparse
import csv
import math
import sys

import numpy as np

SHAPES = ["ring", "sphere", "heart", "helix", "box", "wall", "wave", "land"]


def resample_curve(points, n, closed):
    """n points equally spaced by arc length along a polyline."""
    pts = np.asarray(points, dtype=float)
    if closed:
        pts = np.vstack([pts, pts[:1]])
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    targets = np.linspace(0.0, s[-1], n, endpoint=not closed)
    return np.stack([np.interp(targets, s, pts[:, k]) for k in range(3)], axis=1)


def farthest_points(points, n):
    """Pick n of the given points, each time the one farthest from those already chosen.
    Keeps spacing even around sharp corners where arc-length sampling bunches up."""
    chosen = [0]
    d = np.linalg.norm(points - points[0], axis=1)
    for _ in range(n - 1):
        k = int(np.argmax(d))
        chosen.append(k)
        d = np.minimum(d, np.linalg.norm(points - points[k], axis=1))
    chosen.sort()  # keep slots ordered along the curve
    return points[chosen]


def grid(n, cols, spacing):
    rows = math.ceil(n / cols)
    idx = np.arange(n)
    u = (idx % cols - (cols - 1) / 2) * spacing
    v = (idx // cols - (rows - 1) / 2) * spacing
    return u, v


def launch_pad(n, spacing):
    cols = math.ceil(math.sqrt(2 * n))
    u, v = grid(n, cols, spacing)
    return np.stack([u, v, np.zeros(n)], axis=1)


def shape(name, n, scale, zc):
    if name == "ring":
        t = np.linspace(0, 2 * math.pi, n, endpoint=False)
        r = 6.0 * scale
        return np.stack([r * np.cos(t), r * np.sin(t), np.full(n, zc)], axis=1)
    if name == "sphere":  # Fibonacci lattice
        r = 3.5 * scale
        k = np.arange(n) + 0.5
        phi = np.arccos(1 - 2 * k / n)
        th = math.pi * (1 + 5 ** 0.5) * k
        return np.stack([r * np.cos(th) * np.sin(phi), r * np.sin(th) * np.sin(phi),
                         zc + r * np.cos(phi)], axis=1)
    if name == "heart":  # horizontal outline at height zc
        t = np.linspace(0, 2 * math.pi, 4000, endpoint=False)
        x = 16 * np.sin(t) ** 3
        y = 13 * np.cos(t) - 5 * np.cos(2 * t) - 2 * np.cos(3 * t) - np.cos(4 * t)
        s = 0.5 * scale
        dense = np.stack([s * x, s * (y + 2.5), np.full_like(x, zc)], axis=1)
        return farthest_points(dense, n)
    if name == "helix":  # double helix
        h, r, turns = 5.5 * scale, 3.0 * scale, 1.5
        a = math.ceil(n / 2)
        out = []
        for strand, m in ((0, a), (1, n - a)):
            t = np.linspace(0, 1, m)
            ang = 2 * math.pi * turns * t + strand * math.pi
            out.append(np.stack([r * np.cos(ang), r * np.sin(ang), zc - h / 2 + h * t], axis=1))
        return np.vstack(out)
    if name == "box":  # 3D lattice, two or more layers
        nx = math.ceil(math.sqrt(n / 2))
        nz = math.ceil(n / (nx * nx))
        sp = 2.0 * scale
        pts = [(i, j, k) for k in range(nz) for j in range(nx) for i in range(nx)][:n]
        p = np.array(pts, dtype=float)
        p -= np.array([(nx - 1) / 2, (nx - 1) / 2, (nz - 1) / 2])
        p *= sp
        p[:, 2] += zc
        return p
    if name == "wall":  # vertical grid in the x-z plane
        cols = math.ceil(math.sqrt(2 * n))
        u, v = grid(n, cols, 1.5 * scale)
        return np.stack([u, np.zeros(n), zc + v], axis=1)
    if name == "wave":  # horizontal grid with a sine wave in z
        cols = math.ceil(math.sqrt(n))
        u, v = grid(n, cols, 2.0 * scale)
        return np.stack([u, v, zc + 1.5 * scale * np.sin(u / (2.0 * scale))], axis=1)
    raise ValueError(f"unknown shape {name!r}; choose from {SHAPES}")


def min_separation(p):
    d = np.linalg.norm(p[:, None, :] - p[None, :, :], axis=2)
    d[np.diag_indices(len(p))] = np.inf
    return d.min()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drones", type=int, default=50)
    ap.add_argument("--shapes", default="ring,sphere,heart,helix,box,land",
                    help=f"comma-separated sequence after the launch pad; options: {','.join(SHAPES)}")
    ap.add_argument("--scale", type=float, default=1.0,
                    help="size factor for airborne shapes; smaller = denser (Phase 1 density sweeps)")
    ap.add_argument("--pad-spacing", type=float, default=1.5, help="launch pad grid spacing (m)")
    ap.add_argument("--room", default="20,20,8", help="room size x,y,z (m)")
    ap.add_argument("--center-z", type=float, default=4.0, help="height of shape centers (m)")
    ap.add_argument("--min-sep", type=float, default=0.7,
                    help="warn if slots in a formation are closer than this (m)")
    ap.add_argument("--margin", type=float, default=0.5, help="required clearance from walls/ceiling (m)")
    ap.add_argument("--preassign", choices=["identity", "shuffle"], default="identity",
                    help="identity: slot order as generated; shuffle: random drone-to-slot preassignment")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--plot", action="store_true", help="also save <out>.png with every formation")
    args = ap.parse_args()

    room = np.array([float(v) for v in args.room.split(",")])
    rng = np.random.default_rng(args.seed)
    n = args.drones
    pad = launch_pad(n, args.pad_spacing)
    formations = [("launch", pad)]
    for name in [s.strip() for s in args.shapes.split(",") if s.strip()]:
        pts = pad.copy() if name == "land" else shape(name, n, args.scale, args.center_z)
        if args.preassign == "shuffle" and name != "land":
            pts = pts[rng.permutation(n)]
        formations.append((name, pts))

    ok = True
    half = room / 2
    for f, (name, p) in enumerate(formations):
        sep = min_separation(p)
        lo = np.array([-half[0], -half[1], 0.0]) + args.margin
        hi = np.array([half[0], half[1], room[2]]) - args.margin
        inside = np.all((p[:, :2] >= lo[:2]) & (p[:, :2] <= hi[:2])) and np.all(p[:, 2] <= hi[2])
        flag = ""
        if sep < args.min_sep:
            flag += f"  WARNING: slots closer than {args.min_sep} m"
        if not inside:
            flag += "  ERROR: outside room margin"
            ok = False
        print(f"formation {f:2d} {name:8s} min slot separation {sep:5.2f} m{flag}")
    if not ok:
        sys.exit("some formations do not fit the room; lower --scale or --pad-spacing")

    with open(args.out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["formation", "name", "slot", "x", "y", "z"])
        for f, (name, p) in enumerate(formations):
            for i, (x, y, z) in enumerate(p):
                w.writerow([f, name, i, f"{x:.4f}", f"{y:.4f}", f"{z:.4f}"])
    print(f"wrote {args.out}: {len(formations)} formations x {n} slots")

    if args.plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        cols = min(4, len(formations))
        rows = math.ceil(len(formations) / cols)
        fig = plt.figure(figsize=(4 * cols, 4 * rows))
        for f, (name, p) in enumerate(formations):
            ax = fig.add_subplot(rows, cols, f + 1, projection="3d")
            ax.scatter(p[:, 0], p[:, 1], p[:, 2], s=12)
            ax.set_xlim(-half[0], half[0]); ax.set_ylim(-half[1], half[1]); ax.set_zlim(0, room[2])
            ax.set_title(f"{f}: {name}")
        fig.tight_layout()
        png = args.out.rsplit(".", 1)[0] + ".png"
        fig.savefig(png, dpi=80)
        print(f"wrote {png}")


if __name__ == "__main__":
    main()
