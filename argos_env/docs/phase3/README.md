# Phase 3 — Probabilistic Assignment: Run Log & Guide

Team 5 · RBE 511. Owner: Harsh. This document records exactly what was built, what parameters were chosen, what was run, how it performed (with graphs and videos), and how a teammate can reproduce it.

---

## 1. One-paragraph summary

Phase 3 is the probabilistic-assignment controller for the 50-drone show. Every drone runs the same Buzz script with no coordination: at each formation it looks at the slots within a range and picks one at random, favouring nearer slots, then flies straight to it (no collision avoidance — that is Phase 1's job). We characterised it with a baseline (5 seeds), a parameter sweep (BETA × PICK_RANGE), and a density sweep. The finding is consistent: probabilistic assignment fills only about one third to two fifths of the slots, never completes a formation, and collides heavily. Tuning trades collisions against path length; density only adds collisions. This is the baseline that the coordinated phases (4–5, auctions) and the safe-navigation phase (1, ORCA) must beat.

---

## 2. What the controller does

At each formation change, drone *i*:
1. Looks at every slot of the next formation within `PICK_RANGE` metres of its current position.
2. Gives each a weight `exp(-BETA · distance)` — nearer slots weigh more.
3. Samples one slot in proportion to those weights (inverse-transform sampling).
4. Commits to that slot for the whole 25 s window (re-picking every step would oscillate).
5. Flies straight toward it at up to 1 m/s. No avoidance.

No drone has a global view; each uses only its own position, the show file, and (unused in this phase) the radio. The RNG is seeded per robot by ARGoS from `--seed`, so different seeds give different runs.

---

## 3. Where the files live

All paths are under the cloned repo `Swarm_drone_math_model/argos_env/`.

| File | Path | What it is |
| --- | --- | --- |
| Phase 3 controller | `argos_env/buzz/phase3.bzz` | The Buzz script every drone runs (our work). |
| Ablation controller | `argos_env/buzz/phase3_sep.bzz` | Phase 3 + a minimal reactive separation nudge (Section 7A). |
| Shared Buzz helpers | `argos_env/buzz/lib/show.bzz` | Vectors, neighbours, show clock, `vel_toward`, `command`. Provided by the env. |
| Unsafe example | `argos_env/buzz/examples/naive_goto.bzz` | Straight-line to preassigned slot, no avoidance. The baseline. |
| Experiment file | `argos_env/results/<run>/experiment.argos` | The `.argos` XML is **generated per run** by `tools/run.py` — you do not hand-write it. |
| Plugin (C++) | `argos_env/plugin/` | Drone controller, motion model + collision monitor, show loader. Built into `argos_env/build/libswarm_show.so` by `setup.sh`. |
| Runner | `argos_env/tools/run.py` | Compiles the Buzz script, writes the `.argos`, runs ARGoS, writes results. |
| Analysis | `argos_env/tools/analyze.py` | Completion / collisions / path tables from a run. |
| Rendering | `argos_env/tools/render.py` | Still image + animated GIF of a run. |
| Formations | `argos_env/formations/show50*.csv` | Slot positions. `show50.csv` = default; `show50_s{06,08,10}.csv` = density-sweep shows. |

There is **no hand-written `.argos` file to edit**: `run.py` builds it from the command-line options every time. If you want to see one, open any `argos_env/results/<run>/experiment.argos` after a run.

Result CSVs in this folder: `baseline_seeds.csv`, `param_sweep.csv`, `density_sweep.csv`, `ablation_separation.csv`.

---

## 4. Test parameters we decided

Fixed environment (same for every run unless noted):

| Parameter | Value | Why |
| --- | --- | --- |
| Drones | 50 | Project target fleet. |
| Room | 20 × 20 × 8 m | Env default. |
| Formations | 9 (ring, sphere, heart, helix, box, wall, wave, land) | Default show; `land` returns to pads. |
| Segment time | 25 s / formation (230 s total) | Env default; matches `analyze.py --segment-time 25`. |
| Max speed | 1 m/s | Vehicle limit. |
| Radius | 0.35 m | Vehicle radius. |
| Collision distance | 0.7 m centre-to-centre | A contact is counted below this. |
| Radio range | 5 m | Unused in Phase 3 (no coordination), kept at default. |
| Completion tolerance | 0.3 m | A slot counts as filled when any drone is within this. |

Phase 3 controller parameters (the ones we study):

| Parameter | Baseline | Swept over | Meaning |
| --- | --- | --- | --- |
| `BETA` | 1.0 /m | 0.3, 1.0, 3.0 | Softmax sharpness. Higher = greedier (favours nearest slot); lower = more uniform spread. |
| `PICK_RANGE` | 8.0 m | 4, 8, 16 m | How far a drone looks for candidate slots. |

Seeds: baseline used 1–5; both sweeps used 1–3. Density sweep used shape scales 0.6, 0.8, 1.0 (smaller = denser) with default controller parameters.

---

## 5. What was run

1. **Baseline** — `phase3.bzz` at `BETA=1.0`, `PICK_RANGE=8`, seeds 1–5, default show.
2. **Parameter sweep** — `BETA ∈ {0.3,1.0,3.0}` × `PICK_RANGE ∈ {4,8,16}` m, seeds 1–3 (9 configs × 3 = 27 runs).
3. **Density sweep** — default controller, formations regenerated at `--scale ∈ {0.6,0.8,1.0}`, seeds 1–3 (9 runs).
4. **Reference videos** — `naive_goto` (unsafe baseline) and `phase3` runs rendered to GIF/MP4.

The aggregated tables are in `argos_env/PHASE3_NOTES.md`; the per-run outputs are under `argos_env/results/`.

---

## 6. Results and graphs

Graphs are in `./figures/`.

### 6.1 Baseline coverage per formation — `figures/fig1_baseline_completion.png`

![baseline coverage](figures/fig1_baseline_completion.png)

Open shapes (ring, wall, land) fill partway; dense shapes (heart, helix, box, wave) stay near zero. "Best in window" exceeds "held at end" because committed drones drift off contested slots. No formation ever completes.

Baseline numbers (means, seeds 1–5): drone collisions **489** (428–553), wall collisions 11, min separation ≈ 0 m, mean path **44.1 m**.

### 6.2 Collisions and coverage vs density — `figures/fig2_density.png`

![density](figures/fig2_density.png)

| scale | drone collisions | path/drone (m) | avg best coverage |
| --- | --- | --- | --- |
| 0.6 (dense) | 1154 | 40.3 | 0.418 |
| 0.8 | 679 | 42.6 | 0.382 |
| 1.0 | 488 | 44.5 | 0.358 |

Packing the show roughly doubles collisions (488 → 1154) while coverage barely moves. Density is the main driver of the collision failure.

### 6.3 Parameter sweep — `figures/fig3_param_sweep.png`

![sweep](figures/fig3_param_sweep.png)

Coverage sits in a flat 0.32–0.36 band across the whole grid — **no parameter rescues completion.** Greedier (`BETA=3`) raises collisions and lowers coverage; a wider `PICK_RANGE` lengthens paths and adds collisions with no gain. Best trade-off in the grid: `BETA=1.0`, `PICK_RANGE=4` m (lowest collisions, shortest paths, same coverage).

### 6.4 Bottom line

Probabilistic assignment alone caps coverage around one third of slots, never completes a formation, and collides because it has no avoidance. Tuning and density only move the collision/path cost, not the completion ceiling. This motivates coordination (Phases 4–5) and safe navigation (Phase 1).

---

## 7. Videos

GIFs in this folder (`docs/phase3/`). All are the same 230 s show, viewed from the logged trajectories. (MP4 versions live in the team's local `Project/Phase3/videos/`; not committed.)

| Video | Source run | What to look for |
| --- | --- | --- |
| `naive_unsafe.gif` | `naive_goto` | First attempt: every drone flies straight to its preassigned slot with no avoidance. Heavy crossing and ~380 collisions — the unsafe baseline. |
| `phase3_working.gif` | `phase3_seed1` | Phase 3: drones self-assign probabilistically and spread across slots. The assignment logic works, but coverage is partial and collisions remain (no avoidance yet). |
| `phase3_dense_fail.gif` | `dens_s06_seed1` | Same controller on the densest show (scale 0.6). Targets are packed, contention explodes, ~1154 collisions — shows how density breaks it. |
| `phase3_separation.gif` | `sep_seed1` | Ablation (Section 7A): Phase 3 + a crude separation nudge. Drones keep their spacing; collisions drop from ~488 to ~9, but coverage drops too. |

Use `naive_unsafe` → `phase3_working` to show "what we started with vs the probabilistic version," and `phase3_dense_fail` to show the density failure mode. `phase3_separation.gif` (Section 7A) shows the ablation: drones visibly keep their spacing.

---

## 7A. Ablation — minimal separation nudge

To quantify how much of the collision problem is really an *assignment* problem versus an *avoidance* problem, we ran an ablation: the same probabilistic assignment, with one change to navigation. On top of the straight-line pull to its slot, each drone adds a repulsion away from any neighbour it hears within 1.5 m (linear falloff, gain 1.5), then caps the result at 1 m/s. This is **not** ORCA and **not** Phase 1 — just a crude "push apart when close" term. The controller is `argos_env/buzz/phase3_sep.bzz`; the real `phase3.bzz` is untouched.

Results (means, seeds 1–3):

| Config | drone collisions | min sep (m) | path/drone (m) | avg best coverage |
| --- | --- | --- | --- | --- |
| Phase 3, default (scale 1.0) | 488 | ~0.00 | 44.1 | 0.358 |
| **+ separation**, default | **9** | 0.52 | 47.1 | 0.247 |
| Phase 3, dense (scale 0.6) | 1154 | ~0.00 | 40.3 | 0.418 |
| **+ separation**, dense | **43** | 0.42 | 45.7 | 0.240 |

![ablation](figures/fig4_ablation.png)

Findings:

- **Collisions collapse ~95–98%** (488 → 9 on the default show, 1154 → 43 when dense) from one trivial reactive term.
- **Coverage gets worse** (0.358 → 0.247; 0.418 → 0.240) and paths lengthen: the blind push knocks drones off their target slots, and it does not reach zero collisions (min sep 0.52 < 0.7 m — reactive, one-step-old neighbour data leaves residual contacts).

Takeaway for the project: avoidance is cheap and dominates the collision metric, so collisions are **not** the interesting part of Phase 3 — any avoidance (Phase 1 / ORCA) solves them. What naive avoidance **cannot** fix, and in fact worsens, is **completion**. That keeps the real lever on **assignment quality (Phases 4–5)** and confirms Phase 3's scope: assignment-only, with collisions owned by Phase 1. The ablation is motivation and a data point, not a replacement for the Phase 3 baseline.

---

## 8. How to run it (for teammates)

### 8.1 One-time: the path-with-spaces gotcha

The project path contains a space (`RBE511 - Swarm Intelligence`). ARGoS's XML/file loader (ticpp) fails on spaces — it truncates the path at the first space and reports *"Failed to open file."* Work around it by running through a **space-free symlink** to `argos_env` (or move the repo to a path with no spaces):

```bash
# make a space-free symlink once
ln -sfn "/home/<you>/.../Project/Swarm_drone_math_model/argos_env" /tmp/argosenv
```

### 8.2 One-time: build the environment

```bash
cd /tmp/argosenv
./setup.sh          # builds the C++ plugin, creates .venv, generates show50.csv, smoke test
```

Requires `argos3` and `bzzc` already installed (see `../argos_buzz_installation.pdf`).

### 8.3 Run Phase 3

```bash
PY=/tmp/argosenv/.venv/bin/python
# one run, seed 1
"$PY" /tmp/argosenv/tools/run.py /tmp/argosenv/buzz/phase3.bzz --name phase3_seed1 --seed 1
# analyse it (completion / collisions / paths)
"$PY" /tmp/argosenv/tools/analyze.py /tmp/argosenv/results/phase3_seed1 --segment-time 25
# watch it (GIF + still)
"$PY" /tmp/argosenv/tools/render.py /tmp/argosenv/results/phase3_seed1 --segment-time 25 --gif
# or watch live in the ARGoS window (press Play; F1/F2/F3 switch cameras)
"$PY" /tmp/argosenv/tools/run.py /tmp/argosenv/buzz/phase3.bzz --gui
```

### 8.4 Change the Phase 3 parameters

Edit the two constants at the top of `buzz/phase3.bzz`:

```
PICK_RANGE  = 8.0     # m; candidate radius
BETA        = 1.0     # 1/m; higher = greedier
```

### 8.5 Reproduce the sweeps

Parameter sweep and density sweep driver scripts were used from the scratchpad; the exact grids are in Section 4. Each run is just repeated `run.py` calls with different `--name`, `--seed`, and (for density) `--formations argos_env/formations/show50_s06.csv` etc. Compare runs with:

```bash
"$PY" /tmp/argosenv/tools/analyze.py /tmp/argosenv/results/phase3_seed1 /tmp/argosenv/results/phase3_seed2 ... --segment-time 25 --csv out.csv
```

### 8.6 Where outputs land

Each run writes `argos_env/results/<name>/`: `summary.json` (collisions, min separation, path lengths), `metrics.csv` (per tick), `collisions.csv` (per contact), `trajectory.csv` (positions), `experiment.argos` + `config.json` (exact inputs), and `plots/` (from `analyze.py` / `render.py`). `results/` is not tracked by Git.

---

## 9. Caveats and next steps

- Navigation is straight-line with **no collision avoidance** in Phase 3 (by design — avoidance is Phase 1/ORCA). So the collision counts here are expected to be high and are the baseline ORCA must beat.
- Completion is measured by slot coverage within 0.3 m, not by identity, so it does not matter which drone fills a slot.
- Seeds: baseline 5, sweeps 3. Bump sweeps to 5 for the final report.
- For the head-to-head story we still need **Phase 2 (greedy)** numbers on the same show and seeds, to show where probabilistic beats or loses to greedy.
- Nothing is committed/pushed; pushing is left to the repo owner.
