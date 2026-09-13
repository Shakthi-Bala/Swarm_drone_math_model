"""
Preview render of the "first demonstration" described in
output/pdf/swarm_drone_simulation_implementation_guide.pdf (p.1, p.8-9, p.17-18):

  takeoff -> line -> ring -> simple symbol (5-point star) -> synchronized
  color change -> one recoverable vehicle fault (slot kept empty) ->
  individual landings.

This is NOT the PX4/Gazebo pipeline the guide specifies -- it is a fast,
dependency-light stand-in using the same quintic rest-to-rest interpolant
(guide eq. 13) purely to show what the choreography and fault behavior
will look like before the ROS 2 / PX4 SITL stack is built.

Usage:
    python3 demo_preview.py
Produces:
    ../output/video/swarm_demo_preview.mp4
"""

import os
import sys

# An old setuptools nspkg .pth (matplotlib-3.5.1-nspkg.pth in
# /usr/lib/python3/dist-packages) pre-populates sys.modules['mpl_toolkits']
# at interpreter startup, pointed only at that old, matplotlib-3.10
# incompatible copy (it imports a removed `matplotlib.docstring`). Prepend
# the pip-installed (~/.local) copy to its __path__ so submodule imports
# like `mpl_toolkits.mplot3d` resolve there first.
_local_mpl_toolkits = os.path.expanduser(
    "~/.local/lib/python3.10/site-packages/mpl_toolkits"
)
_mpl_toolkits_mod = sys.modules.get("mpl_toolkits")
if _mpl_toolkits_mod is not None and hasattr(_mpl_toolkits_mod, "__path__"):
    if _local_mpl_toolkits not in _mpl_toolkits_mod.__path__:
        _mpl_toolkits_mod.__path__.insert(0, _local_mpl_toolkits)

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter

N = 5                      # first-milestone fleet size (guide p.5)
FAULT_DRONE = 2             # index of the drone that suffers the injected fault
ROOM_XY = 8.0                # room half-extent used for framing, guide p.5 uses [-8,8]
FPS = 30

# ---------------------------------------------------------------------------
# Quintic rest-to-rest interpolant, guide eq. 13: b(s) = 10s^3 - 15s^4 + 6s^5
# ---------------------------------------------------------------------------
def quintic(s):
    s = np.clip(s, 0.0, 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5


def blend(p0, p1, s):
    """s is a scalar in [0,1]; p0, p1 are same-shaped arrays (points or colors)."""
    b = quintic(np.asarray(s, dtype=float))
    return np.asarray(p0, dtype=float) + (np.asarray(p1, dtype=float) - np.asarray(p0, dtype=float)) * b


lerp_color = blend


# ---------------------------------------------------------------------------
# Formation keyframes (guide sec. "Generate formations", eq. 10)
# ---------------------------------------------------------------------------
def pads():
    xs = np.linspace(-4, 4, N)
    return np.stack([xs, np.full(N, -6.0), np.zeros(N)], axis=1)


def line_formation(z=2.0):
    xs = np.linspace(-4, 4, N)
    return np.stack([xs, np.zeros(N), np.full(N, z)], axis=1)


def ring_formation(z=2.5, R=3.0):
    theta = 2 * np.pi * np.arange(N) / N
    return np.stack([R * np.cos(theta), R * np.sin(theta), np.full(N, z)], axis=1)


def star_formation(z=3.0, R_out=3.5, R_in=1.4):
    # 5-point star: alternate outer/inner radius across 2N vertices, then
    # sample N of them as drone destinations (points, not the connecting body).
    pts = []
    for k in range(N):
        theta = -np.pi / 2 + 2 * np.pi * k / N  # point up
        pts.append([R_out * np.cos(theta), R_out * np.sin(theta), z])
    return np.array(pts)


PADS = pads()
LINE = line_formation()
RING = ring_formation()
STAR = star_formation()

BLUE = (0.20, 0.45, 0.95)
GREEN = (0.15, 0.85, 0.45)
GOLD = (1.00, 0.80, 0.10)
PURPLE = (0.65, 0.25, 0.95)
RED = (0.95, 0.15, 0.15)
WHITE = (0.95, 0.95, 0.95)
GRAY = (0.45, 0.45, 0.45)


# ---------------------------------------------------------------------------
# Build the full timeline as a list of segments.
# Each segment: (n_frames, fn(t_norm) -> (positions[N,3], colors[N,3], active[N] bool))
# ---------------------------------------------------------------------------
segments = []


def seg_takeoff(n):
    def fn(s):
        pos = blend(PADS, LINE, s)
        col = np.tile(blend(GRAY, BLUE, s), (N, 1))
        return pos, col, np.ones(N, bool)
    return n, fn


def seg_hold_const(n, formation, color):
    def fn(s):
        return formation.copy(), np.tile(color, (N, 1)), np.ones(N, bool)
    return n, fn


def seg_transition(n, f0, f1, c0, c1):
    def fn(s):
        pos = blend(f0, f1, s)
        col = np.tile(blend(c0, c1, s), (N, 1))
        return pos, col, np.ones(N, bool)
    return n, fn


def seg_pulse(n, formation, base_color, pulse_color):
    def fn(s):
        # two quick synchronized flashes, all drones identical -> shows sync
        phase = (s * 2) % 1.0
        w = quintic(min(phase, 1 - phase) * 2)
        col = np.tile(blend(base_color, pulse_color, w), (N, 1))
        return formation.copy(), col, np.ones(N, bool)
    return n, fn


def seg_ring_to_star_with_fault(n):
    """Ring -> Star transition. FAULT_DRONE breaks off partway: flashes red,
    aborts at its abort point and descends to land, while the other four
    continue to the star and hold their assigned slot open (guide sec. 18:
    'Preserve the remaining formation' / 'Keep the failed vehicle's slot
    empty')."""
    fault_trigger = 0.35   # fraction of segment when the fault is injected
    fault_land_span = 0.55  # remaining fraction used for the faulted drone to land
    abort_xy = blend(RING[FAULT_DRONE], STAR[FAULT_DRONE], fault_trigger)[:2]
    abort_z = blend(RING[FAULT_DRONE], STAR[FAULT_DRONE], fault_trigger)[2]

    def fn(s):
        pos = np.zeros((N, 3))
        col = np.zeros((N, 3))
        active = np.ones(N, bool)
        for i in range(N):
            if i == FAULT_DRONE:
                if s < fault_trigger:
                    frac = s / fault_trigger
                    pos[i] = blend(RING[i], STAR[i], frac)
                    col[i] = blend(GREEN, RED, frac)
                    active[i] = True
                else:
                    land_frac = min((s - fault_trigger) / fault_land_span, 1.0)
                    z = abort_z * (1 - quintic(land_frac))
                    pos[i] = np.array([abort_xy[0], abort_xy[1], z])
                    col[i] = RED if land_frac < 1.0 else GRAY
                    active[i] = land_frac < 1.0
            else:
                pos[i] = blend(RING[i], STAR[i], s)
                col[i] = blend(GREEN, PURPLE, s)
                active[i] = True
        return pos, col, active
    return n, fn


def seg_individual_landing(n, formation):
    """Remaining active drones land one at a time (staggered), not all at
    once, per guide p.17 'Finish' step; the faulted drone's slot stays
    empty."""
    active_idx = [i for i in range(N) if i != FAULT_DRONE]
    k = len(active_idx)
    starts = np.linspace(0.0, 0.55, k)  # staggered landing start times
    span = 0.45

    def fn(s):
        pos = np.zeros((N, 3))
        col = np.zeros((N, 3))
        active = np.zeros(N, bool)
        for j, i in enumerate(active_idx):
            frac = float(np.clip((s - starts[j]) / span, 0.0, 1.0))
            xy = blend(formation[i][:2], PADS[i][:2], frac)
            z = formation[i][2] * (1 - quintic(frac))
            pos[i] = np.array([xy[0], xy[1], z])
            col[i] = blend(PURPLE, WHITE, frac)
            active[i] = True
        pos[FAULT_DRONE] = np.array([RING[FAULT_DRONE][0], RING[FAULT_DRONE][1], 0.0])
        col[FAULT_DRONE] = GRAY
        active[FAULT_DRONE] = False
        return pos, col, active
    return n, fn


segments.append(seg_takeoff(int(2.0 * FPS)))
segments.append(seg_hold_const(int(1.0 * FPS), LINE, np.array(BLUE)))
segments.append(seg_transition(int(2.0 * FPS), LINE, RING, BLUE, GREEN))
segments.append(seg_pulse(int(1.6 * FPS), RING, GREEN, GOLD))
segments.append(seg_ring_to_star_with_fault(int(3.0 * FPS)))
segments.append(seg_hold_const(int(1.4 * FPS), STAR, np.array(PURPLE)))
segments.append(seg_individual_landing(int(3.0 * FPS), STAR))

total_frames = sum(n for n, _ in segments)


def sample(frame_idx):
    remaining = frame_idx
    for n, fn in segments:
        if remaining < n:
            s = remaining / max(n - 1, 1)
            return fn(s)
        remaining -= n
    n, fn = segments[-1]
    return fn(1.0)


# ---------------------------------------------------------------------------
# Render
# ---------------------------------------------------------------------------
fig = plt.figure(figsize=(8, 8), facecolor="#0b0f14")
ax = fig.add_subplot(111, projection="3d", facecolor="#0b0f14")
ax.set_xlim(-ROOM_XY, ROOM_XY)
ax.set_ylim(-ROOM_XY, ROOM_XY)
ax.set_zlim(0, 6)
ax.set_box_aspect((1, 1, 0.5))
ax.set_axis_off()
title = ax.text2D(0.02, 0.95, "", transform=ax.transAxes, color="white", fontsize=13, family="monospace")
label_stage = ["TAKEOFF"] * segments[0][0] + ["LINE"] * segments[1][0] + \
    ["LINE -> RING"] * segments[2][0] + ["RING (sync color pulse)"] * segments[3][0] + \
    ["RING -> STAR  (fault injected)"] * segments[4][0] + ["STAR HOLD"] * segments[5][0] + \
    ["INDIVIDUAL LANDING"] * segments[6][0]

scat = ax.scatter([], [], [], s=180, depthshade=True)
trails = [ax.plot([], [], [], lw=0.8, color="white", alpha=0.25)[0] for _ in range(N)]
trail_hist = [[] for _ in range(N)]

# ground pads for reference
ax.scatter(PADS[:, 0], PADS[:, 1], PADS[:, 2], s=40, c="#3a4048", marker="s")


def init():
    scat._offsets3d = ([], [], [])
    return [scat, title]


def update(frame):
    pos, col, active = sample(frame)
    xs, ys, zs = pos[:, 0], pos[:, 1], pos[:, 2]
    scat._offsets3d = (xs, ys, zs)
    face_colors = [col[i] if active[i] else (0.3, 0.3, 0.3) for i in range(N)]
    scat.set_facecolor(face_colors)
    scat.set_edgecolor(face_colors)
    for i in range(N):
        trail_hist[i].append((xs[i], ys[i], zs[i]))
        if len(trail_hist[i]) > 40:
            trail_hist[i].pop(0)
        h = np.array(trail_hist[i])
        trails[i].set_data(h[:, 0], h[:, 1])
        trails[i].set_3d_properties(h[:, 2])
        trails[i].set_color(col[i] if active[i] else (0.3, 0.3, 0.3))
    stage = label_stage[frame] if frame < len(label_stage) else label_stage[-1]
    fault_note = "  |  DRONE 3 FAULT -> RECOVERABLE LANDING, SLOT HELD EMPTY" if frame >= sum(n for n, _ in segments[:4]) and frame < sum(n for n, _ in segments[:6]) else ""
    title.set_text(f"Swarm demo preview  |  N={N}  |  t={frame/FPS:5.2f}s  |  {stage}{fault_note}")
    ax.view_init(elev=28, azim=20 + frame * 0.15)
    return [scat, title] + trails


from matplotlib.animation import FuncAnimation

anim = FuncAnimation(fig, update, frames=total_frames, init_func=init, blit=False)

out_path = "/home/alien/Downloads/Swarm_drone_math_model/output/video/swarm_demo_preview.mp4"
writer = FFMpegWriter(fps=FPS, bitrate=4000)
anim.save(out_path, writer=writer)
print("Saved", out_path, "frames:", total_frames, "duration:", total_frames / FPS, "s")
