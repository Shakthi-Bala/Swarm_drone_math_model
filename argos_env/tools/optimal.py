#!/usr/bin/env python3
"""Shortest possible total flight distance for a show, by centralized preplanning.

After every transition the drones occupy exactly the slots of the new formation,
whoever went where. So the transitions are independent, and the minimum total
distance is the sum, over transitions, of a minimum-cost perfect matching between
the slots of consecutive formations (Hungarian method, straight-line distances).

Example:
  tools/optimal.py formations/show50.csv
"""
import argparse
import csv

import numpy as np
from scipy.optimize import linear_sum_assignment


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("formations")
    args = ap.parse_args()

    slots = {}
    names = {}
    with open(args.formations) as fh:
        for r in csv.DictReader(fh):
            f = int(r["formation"])
            names[f] = r["name"]
            slots.setdefault(f, {})[int(r["slot"])] = (float(r["x"]), float(r["y"]), float(r["z"]))
    forms = [np.array([slots[f][i] for i in sorted(slots[f])]) for f in sorted(slots)]
    n = len(forms[0])

    optimal = preassigned = 0.0
    print(f"{'transition':24s} {'optimal':>9s} {'preassigned':>12s}   (m per drone)")
    for f in range(1, len(forms)):
        cost = np.linalg.norm(forms[f - 1][:, None] - forms[f][None], axis=2)
        rows, cols = linear_sum_assignment(cost)
        best, given = cost[rows, cols].sum() / n, np.trace(cost) / n
        optimal += best
        preassigned += given
        print(f"{names[f - 1] + ' -> ' + names[f]:24s} {best:9.2f} {given:12.2f}")
    print(f"{'whole show':24s} {optimal:9.2f} {preassigned:12.2f}")


if __name__ == "__main__":
    main()
