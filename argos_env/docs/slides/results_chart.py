import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
import numpy as np, sys

OPT = 29.9
# (group, label, collisions, closest m, distance m, completion %)   None = not applicable
rows = [
 ("Baseline", "Preassigned, no avoidance", 370, 0.00, 54.0, 100),
 ("Phase 1",  "ORCA, preassigned slots",           1, 0.68, 58.2,  92),
 ("Phase 2",  "Greedy",                          398, 0.00, 19.2,  18),
 ("Phase 2",  "Greedy + claims",                 205, 0.04, 36.1,  96),
 ("Phase 3",  "Probabilistic",                   574, 0.00, 44.0,  36),
 ("Phase 3",  "Probabilistic + claims",          196, 0.05, 52.6,  48),
 ("Phase 3",  "Probabilistic + ORCA",              0, 0.81, 53.5,  31),
 ("Phase 3",  "Probabilistic + claims + ORCA",     0, 0.80, 55.6,  42),
 ("Phase 4",  "Auction (base)",                  388, 0.02, 49.8,  54),
 ("Phase 4",  "Auction + eps-scale",             126, 0.02, 48.7,  52),
 ("Phase 4",  "Auction + switch",               1467, 0.01, 111.2, 45),
 ("Phase 4",  "Decide-then-fly + ORCA",            0, 0.80, 43.9,  43),
 ("Phase 5",  "CBBA",                             45, 0.19, 31.6, 100),
 ("Reference","Optimal (centralized)",          None, None, 29.9, 100),
]
n = len(rows)
INK, INK2, MUTED, GRID, SURF = "#0b0b0b", "#52514e", "#8a8985", "#e6e5e0", "#fcfcfb"
BAR, HL, REF = "#b9b7ae", "#2a78d6", "#52514e"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11, "text.color": INK,
                     "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK})

fig = plt.figure(figsize=(16, 9), dpi=220, facecolor=SURF)
L, R, B, T = 0.235, 0.985, 0.085, 0.765
gap = 0.022
w = (R - L - 3 * gap) / 4
axes = [fig.add_axes([L + k * (w + gap), B, w, T - B], facecolor=SURF) for k in range(4)]
y = np.arange(n)[::-1].astype(float)
# extra space between phase groups
grp = [r[0] for r in rows]
off = 0.0; ys = []
for i in range(n):
    if i and grp[i] != grp[i - 1]: off += 0.45
    ys.append(-(i + off))
ys = np.array(ys)

def color(i):
    return HL if rows[i][1] == "CBBA" else (REF if rows[i][0] == "Reference" else BAR)

def style(ax, title, sub, xmax, ticks, fmt):
    ax.set_xlim(0, xmax); ax.set_ylim(ys.min() - 0.7, 1.25)
    ax.set_xticks(ticks); ax.set_xticklabels([fmt(t) for t in ticks], fontsize=10)
    ax.xaxis.grid(True, color=GRID, lw=1); ax.set_axisbelow(True)
    for s in ("top", "right", "left"): ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(axis="y", length=0); ax.tick_params(axis="x", length=0)
    ax.set_yticks([])
    ax.text(0, 1.06, title, transform=ax.transAxes, fontsize=15, fontweight="bold", color=INK, va="bottom")
    ax.text(0, 1.02, sub, transform=ax.transAxes, fontsize=10.5, color=INK2, va="bottom")

H = 0.62
def bars(ax, vals, xmax, label, clip=None):
    for i, v in enumerate(vals):
        if v is None:
            ax.text(xmax * 0.01, ys[i], "n/a", va="center", fontsize=10, color=MUTED); continue
        shown = min(v, clip) if clip else v
        c = color(i)
        if shown > 0:
            ax.add_patch(FancyBboxPatch((0, ys[i] - H / 2), shown, H, boxstyle=f"round,pad=0,rounding_size={min(0.12, shown/xmax*2)}",
                                        mutation_aspect=xmax / 14, fc=c, ec="none"))
        txt = label(v)
        bold = rows[i][1] == "CBBA"
        inside = (clip and v > clip) or shown / xmax > 0.72
        if inside:
            ax.text(shown - xmax * 0.012, ys[i], txt + ("  ▸" if clip and v > clip else ""), va="center", ha="right", fontsize=10.5,
                    color="white", fontweight="bold")
        else:
            ax.text(shown + xmax * 0.012, ys[i], txt, va="center", ha="left", fontsize=10.5,
                    color=INK if bold else INK2, fontweight="bold" if bold else "normal")

# 1 collisions (axis capped so the 1,467 outlier doesn't flatten the rest)
a = axes[0]; style(a, "Collisions", "fewer is better", 650, [0, 200, 400, 600], lambda t: f"{t:,}")
bars(a, [r[2] for r in rows], 650, lambda v: f"{v:,}", clip=600)
# 2 closest approach
a = axes[1]; style(a, "Closest approach", "larger is safer", 1.05, [0, 0.35, 0.7, 1.0], lambda t: f"{t:g} m")
a.axvline(0.7, color=INK2, lw=1.2, zorder=1)
a.text(0.685, 0.75, "bodies touch at 0.7 m", fontsize=9, color=INK2, va="center", ha="right")
bars(a, [r[3] for r in rows], 1.05, lambda v: f"{v:.2f} m")
# 3 distance per drone, with x optimal
a = axes[2]; style(a, "Distance flown per drone", "shorter is better  ·  × = vs. optimal", 125, [0, 30, 60, 90, 120], lambda t: f"{t:g}")
a.axvline(OPT, color=INK2, lw=1.2, zorder=1)
a.text(OPT + 1.5, 0.75, "optimal 29.9 m", fontsize=9, color=INK2, va="center")
bars(a, [r[4] for r in rows], 125, lambda v: f"{v:.1f} m" + ("" if abs(v - 19.2) < 1e-9 else f"  ({v/OPT:.2f}×)"))
# 4 completion
a = axes[3]; style(a, "Formation completion", "share of slots filled  ·  higher is better", 125, [0, 25, 50, 75, 100], lambda t: f"{t}%")
bars(a, [r[5] for r in rows], 125, lambda v: f"{v}%")

# row labels + phase groups on the left
lab = fig.add_axes([0.005, B, L - 0.012, T - B]); lab.set_xlim(0, 1); lab.set_ylim(ys.min() - 0.7, 1.25); lab.axis("off")
seen = set()
for i, r in enumerate(rows):
    bold = r[1] == "CBBA"
    lab.text(0.99, ys[i], r[1], ha="right", va="center", fontsize=11.5, color=INK, fontweight="bold" if bold else "normal")
    if r[0] not in seen:
        seen.add(r[0]); m = [ys[j] for j in range(n) if rows[j][0] == r[0]]
        lab.text(0.0, max(m), r[0], ha="left", va="center", fontsize=11.5, color=INK2, fontweight="bold")
for k in range(n - 1):
    if grp[k] != grp[k + 1]:
        yy = (ys[k] + ys[k + 1]) / 2
        for ax in [lab] + axes: ax.axhline(yy, color=GRID, lw=1, xmin=0, xmax=1)

fig.text(0.008, 0.958, "CBBA fills every formation while flying only 6% farther than the optimum",
         fontsize=21, fontweight="bold", color=INK)
fig.text(0.008, 0.918, "50 drones, 8 formations, 25 s each. Collision avoidance (ORCA) removes collisions; coordination decides completion and distance.",
         fontsize=12.5, color=INK2)
# legend for the highlight
fig.patches.append(FancyBboxPatch((0.008, 0.868), 0.012, 0.018, boxstyle="round,pad=0,rounding_size=0.002", fc=HL, ec="none", transform=fig.transFigure))
fig.text(0.024, 0.877, "Phase 5 CBBA (this project's final method)", fontsize=11, color=INK, va="center")
fig.patches.append(FancyBboxPatch((0.275, 0.868), 0.012, 0.018, boxstyle="round,pad=0,rounding_size=0.002", fc=BAR, ec="none", transform=fig.transFigure))
fig.text(0.291, 0.877, "other methods", fontsize=11, color=INK, va="center")
fig.patches.append(FancyBboxPatch((0.385, 0.868), 0.012, 0.018, boxstyle="round,pad=0,rounding_size=0.002", fc=REF, ec="none", transform=fig.transFigure))
fig.text(0.401, 0.877, "centralized optimum (reference)", fontsize=11, color=INK, va="center")
fig.text(0.008, 0.022, "One run each (seed 1). Collision: two drone centres closer than 0.7 m (2 × 0.35 m body radius). "
         "× = distance ÷ optimal (29.9 m); not shown for Greedy, which fills only 18% of slots. Collisions axis is cut at 600; Auction + switch had 1,467.",
         fontsize=9.5, color=MUTED)
fig.savefig(sys.argv[1] if len(sys.argv) > 1 else "results_chart.png", facecolor=SURF)
print("wrote", sys.argv[1])
