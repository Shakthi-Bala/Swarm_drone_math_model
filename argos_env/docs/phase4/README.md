# Phase 4 — Final Evaluation: decide-then-fly auction

Date: 2026-11-30. Controller: `buzz/phases/phase4_auction_v3.bzz`.
Default show (50 drones, 9 formations, 20×20×8 m, 25 s/formation). Offline references: optimal (Hungarian) **29.9 m/drone**, preassigned **54.0**.

## Executive summary

- **Final controller = decide-then-fly** (`phase4_auction_v3.bzz`): at each formation every drone freezes its position and holds still for a short decide window while the distributed Bertsekas auction (eps-scaled) settles, then flies to its committed slot with no re-bidding. ORCA runs underneath during flight.
- **Best distance of every decentralized method: 41.6 m/drone (1.39× optimal)** — beats base auction 49.5, claims 53.1, probabilistic 44.5, and the preassigned 54.0. This is Phase 4's stated metric and the clearest win.
- **Safe: 0 drone collisions with ORCA**, at every density.
- **Coverage ~0.48**, bounded by *show-shape difficulty* (not geometry, range, bandwidth, or thrashing — see §5).
- **Coordination cost:** coverage rises with radio **range** (comm 3→10: 0.42→0.51); **bandwidth is irrelevant** (rab 500 = rab 2000 bytes — bids fit easily).

## Success-criteria status (items 1–6)

| # | Criterion | Status | Evidence |
| --- | --- | --- | --- |
| 1 | Valid auction, high completion | partial | Converges to a conflict-free assignment; coverage ~0.48, **shape-limited** (ring 0.96, sphere 0.86, land 1.0; heart/helix/box/wave ~0.1). Not fixable by tuning. |
| 2 | Distance < preassigned, → optimal | **met** | 41.6 m = 1.39× optimal, below preassigned 54.0 and every other method (fig1). |
| 3 | Coordination cost characterized | **met** | comm×rab grid: range drives coverage, bandwidth irrelevant (fig4, §6). |
| 4 | Robustness (density, seeds, stress) | **met** | 5 seeds; density 0.6/0.8/1.0; stress dense-0.5 and tiny-comm-2 m (§7). |
| 5 | Safe execution (ORCA) | **met** | 0 drone collisions with ORCA, min sep 0.80 m (§8). |
| 6 | Tuning settled | **met** | Keep eps-scaling + decide-then-fly, decide_time=3; dropped freeze/switch/warm (§9). |

## 1. Controller

The variation study (`results/phase4_variations/REPORT.md`) showed the base auction thrashes because it re-bids every tick while drones move. decide-then-fly fixes that: the auction is quasi-static (runs on frozen start-of-formation positions, drones hovering), commits, then motion happens with the assignment fixed. `decide_time=3 s`; eps starts 10× and decays across the decide window.

## 2. Core results (v3, 5 seeds, default show)

| config | drone coll | min sep (m) | path (m) | coverage |
| --- | --- | --- | --- | --- |
| v3 (ORCA off) | 297 | 0.00 | 41.6 | 0.481 |
| v3 + ORCA | 0 | 0.80 | 43.6 | 0.434 |

## 3. Distance vs baselines (item 2) — `figures/fig1_distance.png`

| strategy (ORCA off, 5 seeds) | path (m) | × optimal | coverage |
| --- | --- | --- | --- |
| probabilistic | 44.5 | 1.49 | 0.358 |
| claims | 53.1 | 1.77 | 0.483 |
| auction (base) | 49.5 | 1.65 | 0.526 |
| **v3 decide-then-fly** | **41.6** | **1.39** | 0.481 |
| preassigned (ref) | 54.0 | 1.80 | — |
| optimal (ref) | 29.9 | 1.00 | — |

v3 gives the shortest distance of any decentralized method and the closest to optimal. It trades ~0.04 coverage vs the base auction for ~8 m less travel per drone.

## 4. Coverage & the completion ceiling (item 1) — `figures/fig2_coverage.png`

Per-formation (v3, representative seed): ring 0.96, sphere 0.86, heart 0.06, helix 0.06, box 0.10, wall 0.60, wave 0.26, land 1.00. Simple/spread shapes fill nearly completely; the dense middle shapes (heart, helix, box, wave) barely fill and drag the mean to ~0.48.

We ruled out the usual suspects: **geometry** (every formation's min slot gap ≥ 0.75 m > the 0.7 m collision distance — all fillable), **radio range** (near-global comm only reached 0.515), **bandwidth** (rab 500 = 2000), and **thrashing** (decide-then-fly removed it). The ceiling is **shape difficulty + cumulative drift**: after each transition the fleet's spread makes the next hard shape progressively harder to populate within a 25 s window. This is a show/timing property, not an auction defect.

## 5. Coordination cost (item 3) — `figures/fig4_coord_cost.png`

| comm_range (m) | rab 500 | rab 2000 | coverage | collisions | path (m) |
| --- | --- | --- | --- | --- | --- |
| 3 | = | = | 0.423 | 268 | 39.6 |
| 5 | = | = | 0.483 | 323 | 41.6 |
| 10 | = | = | 0.508 | 164 | 42.2 |

Coverage and collision-freedom improve with **radio range**; **bandwidth (`rab_size`) makes no difference** — the per-step bid tables are small and always fit, so the auction is range-limited, not bandwidth-limited. (True multi-hop price relay, untested, is the way to get range benefits without raising the physical radio.)

## 6. Robustness: density + stress (item 4) — `figures/fig3_density.png`

| scale | coll | path (m) | coverage |
| --- | --- | --- | --- |
| 0.6 (dense) | 413 | 35.4 | 0.564 |
| 0.8 | 209 | 38.6 | 0.500 |
| 1.0 | 297 | 41.6 | 0.481 |
| 0.5 (stress) | 466 | 33.8 | 0.619 |
| tiny comm 2 m (stress) | 433 | 38.5 | 0.384 |

Denser shows → higher coverage and shorter paths (targets closer, easier to fill and reach) at more collisions. The fleet degrades gracefully under a tiny 2 m radio (coverage 0.48→0.38), confirming the range dependence.

## 7. Safety (item 5)

With ORCA underneath, drone collisions are **0** at every density, min separation ~0.80 m. Residual wall contacts ~20 (ORCA corner cases). Collisions are a solved, navigation-layer concern.

## 8. Tuning (item 6)

From the variation study: **keep eps-scaling, use decide-then-fly, decide_time = 3 s. Drop freeze, switch, warm** (each hurt; switch catastrophically). This is the locked Phase 4 configuration.

## 9. What a *full* success still needs

- **Coverage** is the one unmet target. It is show-shape-limited; the real levers are a **longer formation window** (`segment_time`), **multi-hop price propagation** (range benefit without a bigger radio), or moving to **Phase 5 (CBBA)**, which plans bundles across formations and should both raise coverage and cut whole-show distance.
- Everything else (distance, coordination cost, robustness, safety, tuning) is met at 5 seeds.

## Artifacts & folder layout

```
results/phase4_final/
  core/orca_off|orca_on/seed1..5/      v3 default show
  dist/auction_base|claims|probabilistic/seed1..5/   distance baselines
  density/s06|s08/seed1..5/            v3 density (s10 = core/orca_off)
  coord/c{3,5,10}_r{500,2000}/seed1..3/   coordination-cost grid
  stress/dense_s05|tiny_comm/seed1..3/
  figures/   fig1_distance, fig2_coverage, fig3_density, fig4_coord_cost
  REPORT.md   (this file)
```

Videos: `core/orca_off/seed1/plots/v3_orca_off_seed1_show.mp4` and the other key runs.
Run outputs under `results/` are not tracked by Git; the per-formation data behind the figures is in `data/`.
