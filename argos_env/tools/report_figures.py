#!/usr/bin/env python3
"""Figures for the written report (main2.tex), drawn from the data committed in docs/ and the
Phase 5 emulator runs in results/. Writes everything to figures/.

  python3 tools/report_figures.py            # from argos_env/
"""
import csv
import json
import os
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Polygon
from PIL import Image
from scipy.optimize import linear_sum_assignment

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "figures")
os.makedirs(OUT, exist_ok=True)

INK, GREY, LIGHT, ACC = "#1a1a1a", "#7a7a7a", "#c8c8c8", "#c0392b"
plt.rcParams.update({
    "font.family": "STIXGeneral", "mathtext.fontset": "stix", "font.size": 8,
    "axes.labelsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
    "axes.linewidth": 0.6, "xtick.major.width": 0.6, "ytick.major.width": 0.6,
    "xtick.major.size": 2.5, "ytick.major.size": 2.5, "axes.spines.top": False,
    "axes.spines.right": False, "legend.frameon": False, "savefig.dpi": 300,
    "savefig.bbox": "tight", "savefig.pad_inches": 0.02, "lines.linewidth": 1.0,
})
COL = 3.35  # column width (in) of the two-column report
FORMS = ["ring", "sphere", "heart", "helix", "box", "wall", "wave", "land"]


def rows(path):
    with open(os.path.join(ROOT, path)) as fh:
        return list(csv.DictReader(fh))


def coverage(r, kind="best"):
    return np.array([float(r[f"{kind}_{k + 1}_{n}"]) for k, n in enumerate(FORMS)])


def save(fig, name):
    fig.savefig(os.path.join(OUT, name))
    plt.close(fig)
    print("wrote", name)


def panel_label(ax, s):
    ax.text(-0.2, 1.02, s, transform=ax.transAxes, fontsize=9, fontweight="bold", va="bottom")


# ---------------------------------------------------------------- renders (copied / downsized)
def renders():
    src = os.path.join(ROOT, "results/emu_p5_cbba/blender/frame_0230.png")
    if os.path.exists(src):
        Image.open(src).convert("RGB").resize((1600, 900), Image.LANCZOS).save(
            os.path.join(OUT, "fig01a_render_n50.jpg"), quality=92)
        print("wrote fig01a_render_n50.jpg")
    Image.open(os.path.join(ROOT, "docs/title/title_side.jpg")).convert("RGB").resize(
        (1600, 900), Image.LANCZOS).save(os.path.join(OUT, "fig01b_render_n150.jpg"), quality=92)
    print("wrote fig01b_render_n150.jpg")
    shutil.copy(os.path.join(ROOT, "docs/formations.png"), os.path.join(OUT, "fig02_show.png"))
    print("wrote fig02_show.png")
    # Phase 2: four formations from the greedy and the claims runs, one row each
    pick = [(0, 1, "ring"), (0, 3, "heart"), (1, 1, "box"), (1, 3, "wave")]
    fig, axs = plt.subplots(2, 4, figsize=(COL * 2.05, 2.75), gridspec_kw=dict(wspace=0.02, hspace=0.04))
    for r, (name, lab) in enumerate((("greedy", "greedy"), ("claims", "greedy + claims"))):
        im = np.asarray(Image.open(os.path.join(ROOT, f"docs/phase2/{name}.png")).convert("RGB"))
        H, W = im.shape[0] // 2, im.shape[1] // 4
        for c, (pr, pc, fname) in enumerate(pick):
            ax = axs[r, c]
            ax.imshow(im[pr * H + 40:(pr + 1) * H - 5, pc * W + 10:(pc + 1) * W - 10])
            ax.set_xticks([]); ax.set_yticks([])
            for sp in ax.spines.values():
                sp.set_visible(False)
            if r == 0:
                ax.set_title(fname, fontsize=8, pad=2)
            if c == 0:
                ax.set_ylabel(lab, fontsize=8)
    save(fig, "fig05_phase2.png")


# ---------------------------------------------------------------- ORCA geometry (2D slice)
def orca_geometry():
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(COL * 2.05, 2.0), gridspec_kw=dict(wspace=0.08, width_ratios=[1.45, 1]))
    p, R, tau = np.array([3.0, 0.9]), 1.0, 2.0
    c, r = p / tau, R / tau
    d = np.linalg.norm(p)
    a = np.arctan2(p[1], p[0]); h = np.arcsin(R / d)
    L = 4.4
    legs = [np.array([np.cos(a + s * h), np.sin(a + s * h)]) for s in (1, -1)]
    t = [c + r * np.array([np.cos(a + s * (np.pi / 2 + h)), np.sin(a + s * (np.pi / 2 + h))]) for s in (1, -1)]
    arc = np.linspace(a + np.pi / 2 + h, a + 3 * np.pi / 2 - h, 40)
    back = np.c_[c[0] + r * np.cos(arc), c[1] + r * np.sin(arc)]
    poly = np.vstack([t[0], L * legs[0], L * legs[1], t[1], back[::-1]])
    ax.add_patch(Polygon(poly, closed=True, fc="#e9e9e9", ec=GREY, lw=0.7))
    ax.add_patch(Circle(p, R, fc="none", ec=GREY, lw=0.5, ls=(0, (3, 2))))
    ax.add_patch(Circle(c, r, fc="none", ec=GREY, lw=0.5, ls=(0, (3, 2))))
    ax.text(p[0] + 0.15, p[1] - R - 0.32, r"radius $2r$ around $\mathbf{p}$", fontsize=6.5, color=GREY, ha="center")
    ax.text(c[0] - 0.15, c[1] - r - 0.3, r"radius $2r/\tau$" "\n" r"around $\mathbf{p}/\tau$", fontsize=6.5, color=GREY, ha="center", va="top")
    ax.text(3.55, 2.05, r"$VO^{\tau}_{i|j}$", fontsize=9)
    vrel = np.array([1.75, 0.82])
    leg = legs[0]
    q = leg * vrel.dot(leg)
    u = q - vrel
    n = u / np.linalg.norm(u)
    ax.annotate("", xy=vrel, xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", lw=0.8, color=INK, mutation_scale=7))
    ax.text(0.55, 0.62, r"$\mathbf{v}_i-\mathbf{v}_j$", fontsize=7.5, rotation=24)
    ax.annotate("", xy=q, xytext=vrel, arrowprops=dict(arrowstyle="-|>", lw=0.9, color=ACC, mutation_scale=7))
    ax.text(*((vrel + q) / 2 + [-0.28, 0.05]), r"$\mathbf{u}$", fontsize=8, color=ACC)
    ax.plot(0, 0, "o", ms=2.5, color=INK)
    ax.text(-0.1, -0.35, r"$\mathbf{0}$", fontsize=7.5)
    ax.set_xlim(-0.4, 4.4); ax.set_ylim(-0.6, 2.9); ax.set_aspect("equal"); ax.axis("off")
    ax.text(-0.4, 2.85, "(a) relative velocity", fontsize=8, va="top")
    # (b) the reciprocal half-space in drone i's own velocity space
    vi = np.array([0.0, 0.0]); o = vi + u / 2
    tang = np.array([-n[1], n[0]])
    s = np.linspace(-2.0, 2.0, 2)
    line = o[None] + s[:, None] * tang[None]
    far = line + 3.0 * n[None]
    ax2.add_patch(Polygon(np.vstack([line, far[::-1]]), fc="#f3dcd9", ec="none"))
    ax2.plot(line[:, 0], line[:, 1], color=ACC, lw=0.9)
    ax2.plot(*vi, "o", ms=2.5, color=INK); ax2.text(vi[0] + 0.06, vi[1] - 0.2, r"$\mathbf{v}_i$", fontsize=7.5)
    ax2.annotate("", xy=o, xytext=vi, arrowprops=dict(arrowstyle="-|>", lw=0.8, color=ACC, mutation_scale=6))
    ax2.text(o[0] - 0.3, o[1] + 0.02, r"$\frac{1}{2}\mathbf{u}$", fontsize=7.5, color=ACC)
    ax2.text(-0.9, 0.85, r"$ORCA^{\tau}_{i|j}$" "\n(allowed)", fontsize=7.5)
    vp = np.array([0.75, -0.55])
    ax2.plot(*vp, "s", ms=2.8, color=GREY); ax2.text(vp[0] + 0.07, vp[1] - 0.05, r"$\mathbf{v}^{\mathrm{pref}}_i$", fontsize=7.5, color=GREY)
    proj = vp - (vp - o).dot(n) * n
    ax2.plot(*proj, "o", ms=3, mfc="white", mec=INK, mew=0.8)
    ax2.annotate("", xy=proj, xytext=vp, arrowprops=dict(arrowstyle="-|>", lw=0.6, color=GREY, mutation_scale=6, ls=(0, (2, 1.5))))
    ax2.text(proj[0] + 0.08, proj[1] + 0.05, r"$\mathbf{v}^{\mathrm{new}}_i$", fontsize=7.5)
    ax2.set_xlim(-1.0, 1.3); ax2.set_ylim(-0.9, 1.45); ax2.set_aspect("equal"); ax2.axis("off")
    ax2.text(-1.0, 1.45, "(b) velocity of drone $i$", fontsize=8, va="top")
    save(fig, "fig03_orca_geometry.png")


# ---------------------------------------------------------------- Phase 1
def phase1():
    R = rows("docs/phase1/summary.csv")
    cr = [r for r in R if r["sweep"] == "crossing" and r["method"] == "orca"]
    Ns = sorted({int(r["drones"]) for r in cr})
    tl = {n: [float(r["t_last_s"]) for r in cr if int(r["drones"]) == n] for n in Ns}
    det = {n: np.mean([float(r["path_m"]) / 7.0 for r in cr if int(r["drones"]) == n]) for n in Ns}
    fig, (a, b) = plt.subplots(1, 2, figsize=(COL * 2.05, 1.75), gridspec_kw=dict(wspace=0.32))
    m = np.array([np.mean(tl[n]) for n in Ns])
    lo = m - np.array([min(tl[n]) for n in Ns]); hi = np.array([max(tl[n]) for n in Ns]) - m
    a.errorbar(Ns, m, yerr=[lo, hi], color=INK, marker="o", ms=3, capsize=2, elinewidth=0.6, label="ORCA (last arrival)")
    a.axhline(7.5, color=GREY, ls="--", lw=0.8)
    a.text(127, 2.2, "straight line, 7.5 s", color=GREY, fontsize=6.5, ha="right")
    for n in Ns:
        a.text(n, m[Ns.index(n)] + hi[Ns.index(n)] + 2.0, f"{det[n]:.2f}", fontsize=6, ha="center", color=GREY)
    a.text(10, 66, r"labels: path $\div$ straight line", fontsize=6, color=GREY)
    a.set_xlabel("drones crossing a 3.5 m sphere"); a.set_ylabel("last arrival (s)")
    a.set_xticks(Ns); a.set_ylim(0, 75)
    panel_label(a, "(a)")
    sp = [r for r in R if r["sweep"] == "spacing"]
    S = sorted({float(r["spacing_m"]) for r in sp})
    f = [np.mean([float(r["at_slot"]) for r in sp if float(r["spacing_m"]) == s]) for s in S]
    b.axvspan(0.55, 0.9, color="#f1f1f1", lw=0)
    b.axvline(0.9, color=ACC, lw=0.8)
    b.text(0.885, 0.15, r"$2r_{\mathrm{orca}} = 0.9$ m", color=ACC, fontsize=6.5, ha="right")
    b.plot(S, f, color=INK, marker="o", ms=3)
    b.set_xlabel("distance between neighboring ring slots (m)"); b.set_ylabel("drones at their slot after 40 s")
    b.set_xlim(0.55, 1.18); b.set_ylim(0, 1.08); b.set_yticks([0, 0.5, 1]); b.set_yticklabels(["0", "50%", "100%"])
    panel_label(b, "(b)")
    save(fig, "fig04_phase1.png")
    for n in Ns:
        print(f"  N={n}: last arrival {np.mean(tl[n]):.1f} s, detour {det[n]:.2f}")


# ---------------------------------------------------------------- Phase 3
def phase3():
    base = rows("docs/phase3/baseline_seeds.csv")
    best = np.mean([coverage(r) for r in base], 0)
    end = np.mean([coverage(r, "end") for r in base], 0)
    fig, (a, b) = plt.subplots(1, 2, figsize=(COL * 2.05, 1.8), gridspec_kw=dict(wspace=0.3, width_ratios=[1.25, 1]))
    x = np.arange(8)
    a.bar(x - 0.19, best, 0.36, color=INK, label="best instant in window")
    a.bar(x + 0.19, end, 0.36, color=LIGHT, label="end of window")
    a.set_xticks(x); a.set_xticklabels(FORMS, rotation=0)
    a.set_ylim(0, 1.05); a.set_yticks([0, 0.5, 1]); a.set_yticklabels(["0", "50%", "100%"])
    a.set_ylabel("slots filled"); a.legend(loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.13))
    panel_label(a, "(a)")
    # (b): coverage vs collisions for every Phase 3 run family
    def pt(path, filt=lambda r: True):
        R = [r for r in rows(path) if filt(r)]
        return np.mean([coverage(r).mean() for r in R]), np.mean([float(r["drone_collisions"]) for r in R])
    sweep = rows("docs/phase3/param_sweep.csv")
    cfg = sorted({r["run"].rsplit("_", 1)[0] for r in sweep})
    for c in cfg:
        cv, co = pt("docs/phase3/param_sweep.csv", lambda r, c=c: r["run"].rsplit("_", 1)[0] == c)
        b.plot(cv, co, "o", ms=3, mfc="none", mec=GREY, mew=0.6)
    dens = {"s06": "scale 0.6", "s08": "scale 0.8"}
    for k, lab in dens.items():
        cv, co = pt("docs/phase3/density_sweep.csv", lambda r, k=k: f"_{k}_" in r["run"])
        b.plot(cv, co, "s", ms=3.2, color=INK); b.annotate(lab, (cv, co), xytext=(4, 0), textcoords="offset points", fontsize=6, va="center")
    cv, co = pt("docs/phase3/baseline_seeds.csv")
    b.plot(cv, co, "s", ms=3.2, color=INK); b.annotate("default", (cv, co), xytext=(4, -1), textcoords="offset points", fontsize=6, va="center")
    for k, lab in (("sep_seed", "+ separation"), ("sep_dens", "+ separation, dense")):
        R = [r for r in rows("docs/phase3/ablation_separation.csv") if r["run"].startswith(k)]
        if R:
            cv = np.mean([coverage(r).mean() for r in R]); co = np.mean([float(r["drone_collisions"]) for r in R])
            b.plot(cv, co, "^", ms=3.5, color=ACC); b.annotate(lab, (cv, co), xytext=(4, 0), textcoords="offset points", fontsize=6, color=ACC, va="center")
    b.plot([], [], "o", ms=3, mfc="none", mec=GREY, label=r"$\beta \times$ range grid")
    b.set_yscale("log"); b.set_xlim(0.2, 0.48); b.set_ylim(4, 3000)
    b.set_xlabel("mean slots filled (best in window)"); b.set_ylabel("drone collisions")
    b.legend(loc="upper left")
    panel_label(b, "(b)")
    save(fig, "fig06_phase3.png")
    print("  phase3 ablation runs:", [r["run"] for r in rows("docs/phase3/ablation_separation.csv")])


# ---------------------------------------------------------------- Phase 4
def phase4():
    off = rows("docs/phase4/data/pf_core_off.csv"); on = rows("docs/phase4/data/pf_core_on.csv")
    b_off = np.mean([coverage(r) for r in off], 0); b_on = np.mean([coverage(r) for r in on], 0)
    print(f"  phase4 v3 coverage off {b_off.mean():.3f} on {b_on.mean():.3f}")
    fig, (a, b) = plt.subplots(1, 2, figsize=(COL * 2.05, 1.8), gridspec_kw=dict(wspace=0.3, width_ratios=[1.25, 1]))
    x = np.arange(8)
    a.bar(x - 0.19, b_off, 0.36, color=INK, label="no avoidance")
    a.bar(x + 0.19, b_on, 0.36, color=LIGHT, label="with ORCA")
    a.set_xticks(x); a.set_xticklabels(FORMS)
    a.set_ylim(0, 1.05); a.set_yticks([0, 0.5, 1]); a.set_yticklabels(["0", "50%", "100%"])
    a.set_ylabel("slots filled (best in window)"); a.legend(loc="upper center", ncol=2, bbox_to_anchor=(0.5, 1.13))
    panel_label(a, "(a)")
    for rab, st, lab in ((500, "-o", "500 B per step"), (2000, "--s", "2000 B per step")):
        cs = [3, 5, 10]
        cvs = [np.mean([coverage(r).mean() for r in rows(f"docs/phase4/data/pf_coord_c{c}_r{rab}.csv")]) for c in cs]
        b.plot(cs, cvs, st, color=INK if rab == 500 else GREY, ms=3, mfc="white" if rab == 2000 else INK, label=lab)
        print(f"  coord rab {rab}:", [round(v, 3) for v in cvs])
    t = rows("docs/phase4/data/pf_stress_tiny.csv")
    cv = np.mean([coverage(r).mean() for r in t])
    b.plot(2, cv, "^", color=ACC, ms=3.5); b.annotate("2 m radio", (2, cv), xytext=(4, -2), textcoords="offset points", fontsize=6, color=ACC)
    b.set_xlabel("radio range (m)"); b.set_ylabel("mean slots filled")
    b.set_xticks([2, 3, 5, 10]); b.set_ylim(0.3, 0.6)
    b.legend(loc="lower right")
    panel_label(b, "(b)")
    save(fig, "fig07_phase4.png")


# ---------------------------------------------------------------- Phase 5
def load_forms(path):
    S = {}
    for r in rows(path):
        S.setdefault(int(r["formation"]), {})[int(r["slot"])] = (float(r["x"]), float(r["y"]), float(r["z"]))
    return [np.array([S[f][i] for i in sorted(S[f])]) for f in sorted(S)]


def phase5():
    forms = load_forms("results/emu_p5_cbba/formations.csv")
    plan = rows("results/emu_p5_cbba/plan.csv")
    N, K = len(forms[0]), len(forms) - 1
    P = np.array([[int(r[f"formation_{k}"]) for k in range(1, K + 1)] for r in plan])
    cb, opt, pre = [], [], []
    pos = forms[0].copy()
    for k in range(1, K + 1):
        tgt = forms[k][P[:, k - 1]]
        cb.append(np.linalg.norm(tgt - pos, axis=1).mean()); pos = tgt
        C = np.linalg.norm(forms[k - 1][:, None] - forms[k][None], axis=2)
        r_, c_ = linear_sum_assignment(C)
        opt.append(C[r_, c_].mean()); pre.append(np.trace(C) / N)
    cb, opt, pre = map(np.array, (cb, opt, pre))
    print(f"  CBBA planned {cb.sum():.2f}  optimal {opt.sum():.2f}  preassigned {pre.sum():.2f} m/drone")
    print("  per transition CBBA/opt:", np.round(cb / opt, 3))
    fig, a = plt.subplots(figsize=(COL, 1.85))
    x = np.arange(K)
    w = 0.27
    a.bar(x - w, pre, w, color=LIGHT, label=f"preassigned ({pre.sum():.1f} m)")
    a.bar(x, cb, w, color=ACC, label=f"CBBA plan ({cb.sum():.1f} m)")
    a.bar(x + w, opt, w, color=INK, label=f"optimal ({opt.sum():.1f} m)")
    names = ["pad", *FORMS]
    a.set_xticks(x); a.set_xticklabels([f"{names[k]}\n→{names[k + 1]}" for k in range(K)], fontsize=6)
    a.set_ylabel("mean distance per drone (m)")
    a.set_ylim(0, 10.5)
    a.legend(loc="upper center", ncol=3, bbox_to_anchor=(0.5, 1.16), fontsize=6.3, handlelength=1.2, columnspacing=0.8)
    save(fig, "fig08_phase5_transitions.png")

    # plan sizes and settling for the scaling table, printed for the text
    for run in ("emu_p5_cbba", "emu_p5_n100", "emu_p5_n150"):
        s = json.load(open(os.path.join(ROOT, "results", run, "summary.json")))
        print(f"  {run}: N={s['num_drones']} chunk={s.get('chunk')} range={s.get('comm_range')} "
              f"path={s['path_length_mean']:.1f} coll={s['drone_collisions']} minsep={s['min_separation']:.2f}")


if __name__ == "__main__":
    renders()
    orca_geometry()
    phase1()
    phase3()
    phase4()
    phase5()
