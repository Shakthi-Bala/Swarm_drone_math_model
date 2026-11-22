#!/usr/bin/env python3
"""Generate test scenarios in the formations-file format.

Formation 0 is the start (drones spawn there, in the air), formation 1 the goal.

  headon     two drones facing each other along x, swapping places
  antipodal  N drones spread over a sphere, each flying to the opposite point

Examples:
  tools/gen_scenario.py headon --out formations/headon.csv
  tools/gen_scenario.py antipodal --drones 50 --radius 3.5 --out formations/antipodal50.csv
"""
import argparse
import csv
import math

import numpy as np


def sphere(n, r):
    """Fibonacci lattice: n nearly evenly spaced points on a sphere."""
    k = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * k / n)
    theta = math.pi * (1 + 5 ** 0.5) * k
    return r * np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], axis=1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", choices=["headon", "antipodal"])
    ap.add_argument("--drones", type=int, default=50, help="antipodal only")
    ap.add_argument("--radius", type=float, default=3.5, help="sphere radius, or half the head-on distance (m)")
    ap.add_argument("--center-z", type=float, default=4.0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    c = np.array([0.0, 0.0, args.center_z])
    if args.scenario == "headon":
        start = np.array([[-args.radius, 0, 0], [args.radius, 0, 0]]) + c
    else:
        start = sphere(args.drones, args.radius) + c
    goal = 2 * c - start

    d = np.linalg.norm(start[:, None] - start[None], axis=2)
    np.fill_diagonal(d, np.inf)
    print(f"{args.scenario}: {len(start)} drones, nearest neighbors {d.min():.2f} m apart, "
          f"each flies {np.linalg.norm(goal - start, axis=1).mean():.1f} m")

    with open(args.out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["formation", "name", "slot", "x", "y", "z"])
        for f, (name, pts) in enumerate([("start", start), ("goal", goal)]):
            for i, (x, y, z) in enumerate(pts):
                w.writerow([f, name, i, f"{x:.4f}", f"{y:.4f}", f"{z:.4f}"])
    print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
